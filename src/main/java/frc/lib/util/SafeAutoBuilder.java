package frc.lib.util;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.lib.util.FieldPositions.CoordinateSystem;
import frc.lib.util.FieldPositions.FieldProfile;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.littletonrobotics.junction.Logger;

/**
 * Pre-flight and runtime autonomous path safety validator, native PathPlanner {@link
 * AutoBuilder#followPath(PathPlannerPath)} wrapper (with deterministic fallback when {@link
 * AutoBuilder} is unconfigured in headless unit tests), and loop-counted timeout decorator using
 * pure AdvantageKit {@code Logger.recordOutput("Auto/...", ...)} telemetry.
 */
public final class SafeAutoBuilder {

  public static final double DEFAULT_MAX_ANGULAR_SPEED_RAD_PER_SEC = 4.71;

  /**
   * Required inward safety inset from field/shop walls ({@code -0.20 m}) passed to {@link
   * FieldFrame#isInsideField(double, double, double)}.
   */
  public static final double PATH_FIELD_INSET_MARGIN_METERS = -0.20;

  private static final double END_TOLERANCE_METERS = 0.18;
  private static final String DETERMINISTIC_FOLLOWER_PROP = "flux.deterministicPathFollower";
  private static final AtomicReference<Boolean> DETERMINISTIC_FOLLOWER_OVERRIDE =
      new AtomicReference<>(null);
  private static final AtomicReference<String> LAST_STATUS = new AtomicReference<>("READY");
  private static final AtomicReference<String> LAST_CANCEL_REASON = new AtomicReference<>("");

  private SafeAutoBuilder() {}

  /**
   * Explicitly enables or clears the deterministic loop-stepped path follower override used by
   * unstepped fast-forward unit tests ({@code null} clears back to {@link
   * #DETERMINISTIC_FOLLOWER_PROP}).
   */
  public static void setDeterministicPathFollowerForTest(Boolean enabled) {
    DETERMINISTIC_FOLLOWER_OVERRIDE.set(enabled);
  }

  private static boolean isDeterministicPathFollowerSelected() {
    if (RobotBase.isReal()) {
      return false;
    }
    Boolean override = DETERMINISTIC_FOLLOWER_OVERRIDE.get();
    if (override != null) {
      return override;
    }
    return Boolean.getBoolean(DETERMINISTIC_FOLLOWER_PROP);
  }

  /** Resets the in-memory diagnostic state prior to simulating or running an autonomous routine. */
  public static void clearLastDiagnostic() {
    LAST_STATUS.set("READY");
    LAST_CANCEL_REASON.set("");
  }

  /** Returns the most recent {@code Auto/Status} string recorded by {@link SafeAutoBuilder}. */
  public static String getLastStatus() {
    return LAST_STATUS.get();
  }

  /**
   * Returns the most recent block/cancel reason recorded by {@link SafeAutoBuilder}, or {@code ""}
   * if all paths passed pre-flight and runtime checks.
   */
  public static String getLastCancelReason() {
    return LAST_CANCEL_REASON.get();
  }

  /** Records a rejected start before any command in the route can run. */
  public static void reportBlockedStart(String reason) {
    LAST_CANCEL_REASON.set(reason);
    LAST_STATUS.set("BLOCKED: " + reason);
    DriverStation.reportWarning("[SafeAuto] " + reason, false);
    Logger.recordOutput("Auto/PreflightPassed", false);
    Logger.recordOutput("Auto/CancelReason", reason);
    Logger.recordOutput("Auto/Status", "BLOCKED: " + reason);
  }

  /** A parent can check this specific leg before a shot and distinguish failure from arrival. */
  public abstract static class GuardedPath extends Command {
    private double arrivalDeadlineSec = Double.POSITIVE_INFINITY;
    private DoubleSupplier fallbackDeadlineSec = () -> Double.POSITIVE_INFINITY;

    public abstract boolean acceptsStart(Pose2d start);

    public abstract boolean failed();

    /** Require measured progress and arrival before this loop-counted deadline. */
    public final GuardedPath requireArrivalWithin(double seconds) {
      if (!Double.isFinite(seconds) || seconds <= 0.0) {
        throw new IllegalArgumentException("Invalid path timeout");
      }
      arrivalDeadlineSec = seconds;
      return this;
    }

    final boolean requiresArrival() {
      return Double.isFinite(arrivalDeadlineSec);
    }

    final int deadlineLoops(double periodSec) {
      double seconds = Math.min(arrivalDeadlineSec, fallbackDeadlineSec.getAsDouble());
      return Double.isFinite(seconds)
          ? Math.max(1, (int) Math.ceil(seconds / periodSec))
          : Integer.MAX_VALUE;
    }

    /** WPILib treats failure as completion too. Never initialize the next action on failure. */
    public final Command andThenOnSuccess(Command next) {
      return new WrapperCommand(andThen(next.unless(this::failed))) {
        @Override
        public boolean isFinished() {
          return failed() || super.isFinished();
        }

        @Override
        public void end(boolean interrupted) {
          super.end(interrupted || failed());
        }
      };
    }
  }

  private record PathRotationStop(double waypointPos, Rotation2d rotation) {}

  private record PathEventStop(double waypointPos, String commandName) {}

  /** Configurable pre-flight and runtime path safety thresholds. */
  public record Limits(
      double maxVelocityMps,
      double maxPositionErrorM,
      double maxStartErrorM,
      double speedOvershootFraction,
      double minEffectiveSpeedMps,
      double collisionDecelMps2,
      double collisionMinSpeedMps,
      int collisionCyclesRequired) {

    public static final Limits DEFAULT = new Limits(4.8, 1.5, 0.50, 0.25, 0.25, 10.0, 0.5, 5);
  }

  /** Result of deterministic pre-flight path validation. */
  public record PreflightReport(
      boolean passed, double startErrorMeters, boolean insideFieldBounds, String statusMessage) {}

  /** Audits a candidate autonomous path against an explicit {@link FieldFrame}. */
  public static PreflightReport auditPath(
      List<Pose2d> pathPoses,
      Pose2d currentRobotPose,
      double pathMaxVelMps,
      Limits limits,
      FieldFrame frame) {
    Limits effectiveLimits = (limits != null) ? limits : Limits.DEFAULT;
    FieldFrame activeFrame = (frame != null) ? frame : FieldPositions.getActiveFrame();
    if (pathPoses == null || pathPoses.isEmpty()) {
      LAST_CANCEL_REASON.set("Empty path poses");
      LAST_STATUS.set("BLOCKED: Empty path poses");
      return new PreflightReport(false, 0.0, false, "Empty path poses");
    }
    if (currentRobotPose == null
        || !Double.isFinite(currentRobotPose.getX())
        || !Double.isFinite(currentRobotPose.getY())
        || !Double.isFinite(currentRobotPose.getRotation().getRadians())
        || !Double.isFinite(pathMaxVelMps)) {
      String msg = "Non-finite robot pose or path velocity";
      LAST_CANCEL_REASON.set(msg);
      LAST_STATUS.set("BLOCKED: " + msg);
      Logger.recordOutput("Auto/PreflightPassed", false);
      Logger.recordOutput("Auto/CancelReason", msg);
      return new PreflightReport(false, Double.POSITIVE_INFINITY, false, msg);
    }

    if (pathMaxVelMps > effectiveLimits.maxVelocityMps()) {
      String msg =
          String.format(
              Locale.US,
              "Path velocity %.2f m/s exceeds limit %.2f m/s",
              pathMaxVelMps,
              effectiveLimits.maxVelocityMps());
      LAST_CANCEL_REASON.set(msg);
      LAST_STATUS.set("BLOCKED: " + msg);
      Logger.recordOutput("Auto/PreflightPassed", false);
      Logger.recordOutput("Auto/CancelReason", msg);
      return new PreflightReport(false, 0.0, true, msg);
    }

    if (pathMaxVelMps < effectiveLimits.minEffectiveSpeedMps()) {
      String msg =
          String.format(
              Locale.US,
              "Path velocity %.2f m/s below deadband floor %.2f m/s",
              pathMaxVelMps,
              effectiveLimits.minEffectiveSpeedMps());
      LAST_CANCEL_REASON.set(msg);
      LAST_STATUS.set("BLOCKED: " + msg);
      Logger.recordOutput("Auto/PreflightPassed", false);
      Logger.recordOutput("Auto/CancelReason", msg);
      return new PreflightReport(false, 0.0, true, msg);
    }

    Pose2d expectedStart = pathPoses.get(0);
    if (expectedStart == null) {
      return new PreflightReport(false, Double.POSITIVE_INFINITY, false, "Missing path start");
    }
    double startErrM =
        currentRobotPose.getTranslation().getDistance(expectedStart.getTranslation());
    Logger.recordOutput("Auto/StartErrorM", startErrM);
    if (startErrM > effectiveLimits.maxStartErrorM()) {
      String msg =
          String.format(
              Locale.US,
              "Start pose error %.2f m exceeds limit %.2f m (robot at (%.2f, %.2f), path expects"
                  + " (%.2f, %.2f) — verify placement)",
              startErrM,
              effectiveLimits.maxStartErrorM(),
              currentRobotPose.getX(),
              currentRobotPose.getY(),
              expectedStart.getX(),
              expectedStart.getY());
      LAST_CANCEL_REASON.set(msg);
      LAST_STATUS.set("BLOCKED: " + msg);
      Logger.recordOutput("Auto/PreflightPassed", false);
      Logger.recordOutput("Auto/CancelReason", msg);
      return new PreflightReport(false, startErrM, true, msg);
    }

    FieldProfile profile = activeFrame.effectiveFieldProfile();
    for (Pose2d p : pathPoses) {
      if (p == null
          || !activeFrame.isInsideField(p.getX(), p.getY(), PATH_FIELD_INSET_MARGIN_METERS)) {
        String msg =
            String.format(
                Locale.US,
                "Waypoint (%.2f, %.2f) exits %s bounds (inset %.2f m)",
                (p != null) ? p.getX() : Double.NaN,
                (p != null) ? p.getY() : Double.NaN,
                profile.name(),
                Math.abs(PATH_FIELD_INSET_MARGIN_METERS));
        LAST_CANCEL_REASON.set(msg);
        LAST_STATUS.set("BLOCKED: " + msg);
        Logger.recordOutput("Auto/PreflightPassed", false);
        Logger.recordOutput("Auto/CancelReason", msg);
        return new PreflightReport(false, startErrM, false, msg);
      }
    }

    LAST_STATUS.set("READY");
    Logger.recordOutput("Auto/PreflightPassed", true);
    Logger.recordOutput("Auto/CancelReason", "");
    return new PreflightReport(true, startErrM, true, "READY");
  }

  /**
   * Audits a candidate autonomous path against starting pose alignment, velocity bounds, and active
   * {@link FieldPositions} field/shop boundaries.
   */
  public static PreflightReport auditPath(
      List<Pose2d> pathPoses,
      Pose2d currentRobotPose,
      double pathMaxVelMps,
      Limits limits,
      CoordinateSystem sys,
      FieldProfile profile) {
    FieldFrame frame =
        FieldPositions.getActiveFrame().withCoordinateSystem(sys).withFieldProfile(profile);
    return auditPath(pathPoses, currentRobotPose, pathMaxVelMps, limits, frame);
  }

  /** Wraps an autonomous command with pre-flight and runtime path/collision monitoring. */
  public static Command wrap(
      Command innerCommand,
      List<Pose2d> pathPoses,
      double pathMaxVelMps,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> stopConsumer,
      Limits limits) {
    return wrap(
        innerCommand,
        pathPoses,
        pathMaxVelMps,
        poseSupplier,
        velocitySupplier,
        stopConsumer,
        limits,
        () -> 0.020);
  }

  /**
   * Wraps an autonomous command with pre-flight and runtime path/collision monitoring at {@code
   * dt}.
   */
  public static Command wrap(
      Command innerCommand,
      List<Pose2d> pathPoses,
      double pathMaxVelMps,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> stopConsumer,
      Limits limits,
      DoubleSupplier loopPeriodSecSupplier) {
    Runnable safeStop =
        (stopConsumer != null) ? () -> stopConsumer.accept(new ChassisSpeeds()) : () -> {};
    return wrap(
        innerCommand,
        pathPoses,
        pathMaxVelMps,
        poseSupplier,
        velocitySupplier,
        safeStop,
        limits,
        loopPeriodSecSupplier);
  }

  /**
   * Wraps an autonomous command with pre-flight and runtime path/collision monitoring at {@code dt}
   * using a neutral {@code stopAction} callback on overshoot, collision, or cancel.
   */
  public static Command wrap(
      Command innerCommand,
      List<Pose2d> pathPoses,
      double pathMaxVelMps,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Runnable stopAction,
      Limits limits,
      DoubleSupplier loopPeriodSecSupplier) {
    return wrap(
        innerCommand,
        () -> pathPoses,
        pathMaxVelMps,
        poseSupplier,
        velocitySupplier,
        stopAction,
        limits,
        loopPeriodSecSupplier,
        FieldPositions::getActiveFrame);
  }

  /** Full dynamic-pose / {@link FieldFrame}-injected safety wrapper. */
  public static Command wrap(
      Command innerCommand,
      Supplier<List<Pose2d>> pathPosesSupplier,
      double pathMaxVelMps,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Runnable stopAction,
      Limits limits,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<FieldFrame> fieldFrameSupplier) {
    return wrap(
        innerCommand,
        pathPosesSupplier,
        pathMaxVelMps,
        poseSupplier,
        velocitySupplier,
        stopAction,
        limits,
        loopPeriodSecSupplier,
        fieldFrameSupplier,
        () -> false,
        () -> "");
  }

  /**
   * Full dynamic-pose / {@link FieldFrame}-injected safety wrapper that cancels loudly when the
   * active {@link frc.lib.drive.VirtualGeofence} stops motion instead of silently finishing.
   */
  public static GuardedPath wrap(
      Command innerCommand,
      Supplier<List<Pose2d>> pathPosesSupplier,
      double pathMaxVelMps,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Runnable stopAction,
      Limits limits,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<FieldFrame> fieldFrameSupplier,
      BooleanSupplier geofenceBlockedSupplier,
      Supplier<String> geofenceBlockReasonSupplier) {
    Command safeInner = (innerCommand != null) ? innerCommand : Commands.none();
    Supplier<List<Pose2d>> safePosesSupplier =
        (pathPosesSupplier != null) ? pathPosesSupplier : List::of;
    Supplier<Pose2d> safePoseSupplier = (poseSupplier != null) ? poseSupplier : () -> Pose2d.kZero;
    Supplier<ChassisSpeeds> safeVelSupplier =
        (velocitySupplier != null) ? velocitySupplier : ChassisSpeeds::new;
    DoubleSupplier safeDtSupplier =
        (loopPeriodSecSupplier != null) ? loopPeriodSecSupplier : () -> 0.020;
    Runnable safeStopAction = (stopAction != null) ? stopAction : () -> {};
    Limits safeLimits = (limits != null) ? limits : Limits.DEFAULT;
    Supplier<FieldFrame> safeFrameSupplier =
        (fieldFrameSupplier != null) ? fieldFrameSupplier : FieldPositions::getActiveFrame;
    BooleanSupplier safeGeofenceBlockedSupplier =
        (geofenceBlockedSupplier != null) ? geofenceBlockedSupplier : () -> false;
    Supplier<String> safeGeofenceReasonSupplier =
        (geofenceBlockReasonSupplier != null) ? geofenceBlockReasonSupplier : () -> "";

    return new GuardedPath() {
      private boolean cancelled = false;
      private int remainingLoops;
      private int nextWaypoint;
      private boolean arrived;
      private boolean innerInitialized = false;
      private double prevSpeed = 0.0;
      private int collisionCycles = 0;
      private List<Pose2d> cachedPathPoses = List.of();

      {
        addRequirements(safeInner.getRequirements().toArray(new Subsystem[0]));
      }

      @Override
      public boolean acceptsStart(Pose2d start) {
        return acceptsStart(start, safePosesSupplier.get());
      }

      private boolean acceptsStart(Pose2d start, List<Pose2d> poses) {
        PreflightReport report =
            auditPath(poses, start, pathMaxVelMps, safeLimits, safeFrameSupplier.get());
        if (!report.passed()) {
          reportBlockedStart(report.statusMessage());
        }
        return report.passed();
      }

      @Override
      public boolean failed() {
        return cancelled;
      }

      private void abort(String reason) {
        cancelled = true;
        LAST_CANCEL_REASON.set(reason);
        LAST_STATUS.set("CANCELLED: " + reason);
        DriverStation.reportWarning("[SafeAuto] " + reason, false);
        Logger.recordOutput("Auto/CancelReason", reason);
        Logger.recordOutput("Auto/Status", "CANCELLED: " + reason);
        safeStopAction.run();
      }

      @Override
      public void initialize() {
        innerInitialized = false;
        prevSpeed = 0.0;
        collisionCycles = 0;
        remainingLoops = deadlineLoops(Math.max(0.002, safeDtSupplier.getAsDouble()));
        nextWaypoint = 0;
        arrived = false;
        LAST_CANCEL_REASON.set("");
        List<Pose2d> rawPoses = safePosesSupplier.get();
        cancelled = !acceptsStart(safePoseSupplier.get(), rawPoses);
        if (cancelled) {
          safeStopAction.run();
          return;
        }
        cachedPathPoses = List.copyOf(rawPoses);
        LAST_STATUS.set("Running");
        Logger.recordOutput("Auto/Status", "Running");
        safeInner.initialize();
        innerInitialized = true;
      }

      @Override
      public void execute() {
        if (cancelled) {
          return;
        }
        double maxPosErrM = safeLimits.maxPositionErrorM();
        if (!cachedPathPoses.isEmpty() && Double.isFinite(maxPosErrM) && maxPosErrM > 0.0) {
          Pose2d currentPose = safePoseSupplier.get();
          double posErrM =
              (currentPose != null)
                  ? distanceToPolylineMeters(currentPose.getTranslation(), cachedPathPoses)
                  : Double.POSITIVE_INFINITY;
          Logger.recordOutput("Auto/PositionErrorM", posErrM);
          if (!Double.isFinite(posErrM) || posErrM > maxPosErrM) {
            String reason =
                String.format(
                    Locale.US, "Position error %.2f m exceeds limit %.2f m", posErrM, maxPosErrM);
            abort(reason);
            return;
          }
          // The Hub loop ends just 5 cm from its start. Endpoint proximity alone would let a
          // stationary robot pass. Check measured progress through the corridor in path order.
          if (requiresArrival()) {
            while (nextWaypoint < cachedPathPoses.size()
                && currentPose
                        .getTranslation()
                        .getDistance(cachedPathPoses.get(nextWaypoint).getTranslation())
                    <= maxPosErrM) {
              nextWaypoint++;
            }
          }
        }
        safeInner.execute();

        if (safeGeofenceBlockedSupplier.getAsBoolean()) {
          String rawReason = safeGeofenceReasonSupplier.get();
          String reason =
              (rawReason != null && !rawReason.isBlank())
                  ? rawReason
                  : "VirtualGeofence blocked drive command";
          abort(reason);
          return;
        }

        ChassisSpeeds speeds = safeVelSupplier.get();
        double speed =
            (speeds != null) ? Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) : 0.0;
        double allowedSpeed = pathMaxVelMps * (1.0 + safeLimits.speedOvershootFraction());
        Logger.recordOutput("Auto/CurrentSpeedMps", speed);

        if (speed > allowedSpeed) {
          abort("Speed overshoot");
          return;
        }

        double dt = Math.max(0.002, safeDtSupplier.getAsDouble());
        double decel = (prevSpeed - speed) / dt;
        if (decel > safeLimits.collisionDecelMps2()
            && prevSpeed > safeLimits.collisionMinSpeedMps()) {
          collisionCycles++;
        } else {
          collisionCycles = 0;
        }
        prevSpeed = speed;
        if (collisionCycles >= safeLimits.collisionCyclesRequired()) {
          abort("Collision detected");
        } else if (requiresArrival() && safeInner.isFinished()) {
          // Native PathPlanner completion is timer-based, not a measurement of arrival.
          Pose2d end = cachedPathPoses.get(cachedPathPoses.size() - 1);
          double distance =
              safePoseSupplier.get().getTranslation().getDistance(end.getTranslation());
          if (!(distance < END_TOLERANCE_METERS)) {
            abort("Path ended short of goal");
          } else if (nextWaypoint < cachedPathPoses.size()) {
            abort("Path ended without reaching all waypoints");
          } else {
            arrived = true;
          }
        } else if (--remainingLoops <= 0 && !safeInner.isFinished()) {
          abort("Path timed out");
        }
      }

      @Override
      public boolean isFinished() {
        return cancelled || (requiresArrival() ? arrived : safeInner.isFinished());
      }

      @Override
      public void end(boolean interrupted) {
        if (innerInitialized) {
          safeInner.end(cancelled || interrupted);
          innerInitialized = false;
        }
        if (cancelled) {
          safeStopAction.run();
        } else {
          if (interrupted) {
            cancelled = true;
            safeStopAction.run();
          }
          String status = interrupted ? "Interrupted" : "Done";
          LAST_STATUS.set(status);
          Logger.recordOutput("Auto/Status", status);
        }
      }
    };
  }

  /**
   * Computes the zero-allocation Euclidean distance (meters) from {@code point} to the polyline
   * defined by {@code poses} (or {@code Double.POSITIVE_INFINITY} for null/non-finite points).
   */
  public static double distanceToPolylineMeters(Translation2d point, List<Pose2d> poses) {
    if (poses == null || poses.isEmpty()) {
      return 0.0;
    }
    if (point == null || !Double.isFinite(point.getX()) || !Double.isFinite(point.getY())) {
      return Double.POSITIVE_INFINITY;
    }
    double px = point.getX();
    double py = point.getY();
    if (poses.size() == 1) {
      Pose2d only = poses.get(0);
      return (only != null)
          ? Math.hypot(px - only.getX(), py - only.getY())
          : Double.POSITIVE_INFINITY;
    }
    double minDistSq = Double.POSITIVE_INFINITY;
    for (int i = 0; i + 1 < poses.size(); i++) {
      Pose2d a = poses.get(i);
      Pose2d b = poses.get(i + 1);
      if (a == null || b == null) {
        continue;
      }
      double ax = a.getX();
      double ay = a.getY();
      double dx = b.getX() - ax;
      double dy = b.getY() - ay;
      double lenSq = dx * dx + dy * dy;
      double cx;
      double cy;
      if (lenSq <= 1e-18) {
        cx = ax;
        cy = ay;
      } else {
        double t = MathUtil.clamp(((px - ax) * dx + (py - ay) * dy) / lenSq, 0.0, 1.0);
        cx = ax + t * dx;
        cy = ay + t * dy;
      }
      double ex = px - cx;
      double ey = py - cy;
      double distSq = ex * ex + ey * ey;
      if (distSq < minDistSq) {
        minDistSq = distSq;
      }
    }
    return Math.sqrt(minDistSq);
  }

  /**
   * Builds a PathPlanner path-following command wrapped in pre-flight and runtime safety guards,
   * using native {@link AutoBuilder#followPath(PathPlannerPath)} when configured for {@code
   * driveSubsystem} and falling back deterministically for headless unit tests where {@link
   * AutoBuilder} is unconfigured.
   */
  public static Command followPathCommand(
      String pathName,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer) {
    return followPathCommand(
        pathName,
        driveSubsystem,
        loopPeriodSecSupplier,
        poseSupplier,
        velocitySupplier,
        robotRelativeVelocityConsumer,
        DEFAULT_MAX_ANGULAR_SPEED_RAD_PER_SEC);
  }

  public static Command followPathCommand(
      String pathName,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      double maxAngularSpeedRadPerSec) {
    Runnable fallbackStop =
        (robotRelativeVelocityConsumer != null)
            ? () -> robotRelativeVelocityConsumer.accept(new ChassisSpeeds())
            : () -> {};
    return followPathCommand(
        pathName,
        driveSubsystem,
        loopPeriodSecSupplier,
        poseSupplier,
        velocitySupplier,
        robotRelativeVelocityConsumer,
        fallbackStop,
        maxAngularSpeedRadPerSec,
        FieldPositions::getActiveFrame);
  }

  public static Command followPathCommand(
      String pathName,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      Runnable stopOutputsAction,
      double maxAngularSpeedRadPerSec) {
    return followPathCommand(
        pathName,
        driveSubsystem,
        loopPeriodSecSupplier,
        poseSupplier,
        velocitySupplier,
        robotRelativeVelocityConsumer,
        stopOutputsAction,
        maxAngularSpeedRadPerSec,
        FieldPositions::getActiveFrame);
  }

  public static Command followPathCommand(
      String pathName,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      Runnable stopOutputsAction,
      double maxAngularSpeedRadPerSec,
      Supplier<FieldFrame> fieldFrameSupplier) {
    return followPathCommand(
        pathName,
        driveSubsystem,
        loopPeriodSecSupplier,
        poseSupplier,
        velocitySupplier,
        robotRelativeVelocityConsumer,
        stopOutputsAction,
        maxAngularSpeedRadPerSec,
        fieldFrameSupplier,
        () -> false,
        () -> "");
  }

  public static GuardedPath followPathCommand(
      String pathName,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> velocitySupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      Runnable stopOutputsAction,
      double maxAngularSpeedRadPerSec,
      Supplier<FieldFrame> fieldFrameSupplier,
      BooleanSupplier geofenceBlockedSupplier,
      Supplier<String> geofenceBlockReasonSupplier) {
    Runnable safeStopAction =
        (stopOutputsAction != null)
            ? stopOutputsAction
            : (robotRelativeVelocityConsumer != null
                ? () -> robotRelativeVelocityConsumer.accept(new ChassisSpeeds())
                : () -> {});
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
      String rawJson = readPathJson(pathName);
      boolean localOrigin = isLocalOriginPath(rawJson);
      Supplier<FieldFrame> safeFrameSupplier =
          (fieldFrameSupplier != null) ? fieldFrameSupplier : FieldPositions::getActiveFrame;
      FieldFrame initialFrame = safeFrameSupplier.get();

      double maxVel = path.getGlobalConstraints().maxVelocityMPS();
      double maxAccel = path.getGlobalConstraints().maxAccelerationMPSSq();
      Supplier<List<Pose2d>> activePosesSupplier =
          () -> {
            FieldFrame frame = safeFrameSupplier.get();
            if (localOrigin) {
              return path.getPathPoses();
            }
            PathPlannerPath oriented =
                (!path.preventFlipping && frame.isRedAlliance()) ? path.flipPath() : path;
            return transformPathPosesForFrame(oriented.getPathPoses(), frame, false);
          };

      Command fallbackCmd =
          buildDeterministicFallbackCommand(
              pathName,
              path,
              rawJson,
              localOrigin,
              maxVel,
              maxAccel,
              Math.max(0.5, maxAngularSpeedRadPerSec),
              activePosesSupplier,
              safeFrameSupplier,
              driveSubsystem,
              loopPeriodSecSupplier,
              poseSupplier,
              robotRelativeVelocityConsumer,
              safeStopAction);

      Command rawCmd = fallbackCmd;
      if (AutoBuilder.isConfigured()
          && !localOrigin
          && initialFrame.coordinateSystem() == CoordinateSystem.WALL_BLUE_2026) {
        Command nativeFollow = AutoBuilder.followPath(path);
        if (driveSubsystem == null || nativeFollow.getRequirements().contains(driveSubsystem)) {
          rawCmd =
              Commands.either(
                  fallbackCmd, nativeFollow, SafeAutoBuilder::isDeterministicPathFollowerSelected);
        }
      }

      GuardedPath guarded =
          wrap(
              rawCmd,
              activePosesSupplier,
              maxVel,
              poseSupplier,
              velocitySupplier,
              safeStopAction,
              Limits.DEFAULT,
              loopPeriodSecSupplier,
              safeFrameSupplier,
              geofenceBlockedSupplier,
              geofenceBlockReasonSupplier);
      // Preserve the deterministic follower's travel budget without applying it to native paths.
      boolean fallbackOnly = rawCmd == fallbackCmd;
      double fallbackSeconds = path.getPoint(path.numPoints() - 1).distanceAlongPath / 0.80 + 2.5;
      guarded.fallbackDeadlineSec =
          () ->
              fallbackOnly || isDeterministicPathFollowerSelected()
                  ? fallbackSeconds
                  : Double.POSITIVE_INFINITY;
      return guarded;
    } catch (Exception e) {
      String reason = "Failed to load PathPlanner path: " + pathName;
      DriverStation.reportError(reason, e.getStackTrace());
      return new GuardedPath() {
        {
          if (driveSubsystem != null) {
            addRequirements(driveSubsystem);
          }
        }

        @Override
        public boolean acceptsStart(Pose2d start) {
          reportBlockedStart(reason);
          return false;
        }

        @Override
        public void initialize() {
          reportBlockedStart(reason);
          safeStopAction.run();
        }

        @Override
        public boolean failed() {
          return true;
        }

        @Override
        public boolean isFinished() {
          return true;
        }
      };
    }
  }

  /** Returns the expected starting pose of a PathPlanner path if present on disk. */
  public static Optional<Pose2d> getPathStartingPose(String pathName) {
    return getPathStartingPose(pathName, FieldPositions.getActiveFrame());
  }

  /** Returns the expected starting pose of a PathPlanner path resolved for {@code frame}. */
  public static Optional<Pose2d> getPathStartingPose(String pathName, FieldFrame frame) {
    FieldFrame activeFrame = (frame != null) ? frame : FieldPositions.getActiveFrame();
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
      boolean localOrigin = isLocalOriginPath(readPathJson(pathName));
      PathPlannerPath oriented =
          (!localOrigin && !path.preventFlipping && activeFrame.isRedAlliance())
              ? path.flipPath()
              : path;
      Optional<Pose2d> holonomicStart = oriented.getStartingHolonomicPose();
      if (holonomicStart.isPresent()) {
        return Optional.of(transformPoseForFrame(holonomicStart.get(), activeFrame, localOrigin));
      }
      List<Pose2d> poses = oriented.getPathPoses();
      return poses.isEmpty()
          ? Optional.empty()
          : Optional.of(transformPoseForFrame(poses.get(0), activeFrame, localOrigin));
    } catch (Exception e) {
      return Optional.empty();
    }
  }

  /**
   * Wraps {@code command} with a deterministic 50 Hz (20 ms) loop-count timeout so autonomous
   * sequences advance identically in both real-time 50 Hz execution and fast-forward unit-test
   * simulation without mutating global HAL clock state.
   */
  public static Command withLoopTimeout(Command command, double timeoutSeconds) {
    return withLoopTimeout(command, timeoutSeconds, 0.020);
  }

  /**
   * Wraps {@code command} with an exact, idempotent loop-count timeout parameterized on {@code dt}.
   * Runs {@code command.execute()} at most {@code maxLoops = round(timeoutSeconds / dt)} times
   * regardless of how many times {@link Command#isFinished()} is polled.
   */
  public static Command withLoopTimeout(
      Command command, double timeoutSeconds, double loopPeriodSec) {
    if (command == null || !Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0.0) {
      return Commands.none();
    }
    double safeDt = (Double.isFinite(loopPeriodSec) && loopPeriodSec > 0.0) ? loopPeriodSec : 0.020;
    final int maxLoops = Math.max(1, (int) Math.round(timeoutSeconds / safeDt));
    return new Command() {
      private int executedLoops = 0;

      {
        addRequirements(command.getRequirements().toArray(new Subsystem[0]));
      }

      @Override
      public void initialize() {
        executedLoops = 0;
        command.initialize();
      }

      @Override
      public void execute() {
        command.execute();
        executedLoops++;
      }

      @Override
      public boolean isFinished() {
        return executedLoops >= maxLoops || command.isFinished();
      }

      @Override
      public void end(boolean interrupted) {
        command.end(interrupted || !command.isFinished());
      }
    };
  }

  /**
   * Pauses a command sequence for {@code durationSeconds} using deterministic 50 Hz (20 ms) loop
   * counting rather than wall-clock {@code Commands.waitSeconds}.
   */
  public static Command waitLoopSeconds(double durationSeconds) {
    return waitLoopSeconds(durationSeconds, 0.020);
  }

  /**
   * Pauses a command sequence for {@code durationSeconds} parameterized on loop period {@code dt}.
   */
  public static Command waitLoopSeconds(double durationSeconds, double loopPeriodSec) {
    if (!Double.isFinite(durationSeconds) || durationSeconds <= 0.0) {
      return Commands.none();
    }
    return withLoopTimeout(Commands.idle(), durationSeconds, loopPeriodSec);
  }

  private static Command buildDeterministicFallbackCommand(
      String pathName,
      PathPlannerPath path,
      String rawJson,
      boolean localOrigin,
      double maxVel,
      double maxAccel,
      double maxAngularSpeedRadPerSec,
      Supplier<List<Pose2d>> activePosesSupplier,
      Supplier<FieldFrame> fieldFrameSupplier,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      Runnable stopOutputsAction) {
    Set<Subsystem> reqs = (driveSubsystem != null) ? Set.of(driveSubsystem) : Set.of();
    return Commands.defer(
        () -> {
          FieldFrame frame = fieldFrameSupplier.get();
          List<Pose2d> poses = activePosesSupplier.get();
          boolean flipForRed = !localOrigin && !path.preventFlipping && frame.isRedAlliance();
          PathPlannerPath oriented = flipForRed ? path.flipPath() : path;
          Rotation2d endRotation =
              transformRotationForFrame(oriented.getGoalEndState().rotation(), frame, localOrigin);
          Rotation2d rawStartRotation =
              oriented.getStartingHolonomicPose().map(Pose2d::getRotation).orElse(Rotation2d.kZero);
          Rotation2d startRotation =
              transformRotationForFrame(rawStartRotation, frame, localOrigin);

          int numSegments = Math.max(1, countWaypoints(rawJson) - 1);
          List<PathRotationStop> rotStops =
              parseRotationStops(
                  rawJson, numSegments, startRotation, endRotation, frame, localOrigin, flipForRed);
          List<PathEventStop> eventStops = parseEventStops(rawJson);
          return createDeterministicPathCommand(
              pathName,
              poses,
              maxVel,
              maxAccel,
              maxAngularSpeedRadPerSec,
              numSegments,
              rotStops,
              eventStops,
              driveSubsystem,
              loopPeriodSecSupplier,
              poseSupplier,
              robotRelativeVelocityConsumer,
              stopOutputsAction);
        },
        reqs);
  }

  private static Command createDeterministicPathCommand(
      String pathName,
      List<Pose2d> poses,
      double maxVel,
      double maxAccel,
      double maxAngularSpeedRadPerSec,
      int numSegments,
      List<PathRotationStop> rotStops,
      List<PathEventStop> eventStops,
      Subsystem driveSubsystem,
      DoubleSupplier loopPeriodSecSupplier,
      Supplier<Pose2d> poseSupplier,
      Consumer<ChassisSpeeds> robotRelativeVelocityConsumer,
      Runnable stopOutputsAction) {
    final int n = poses.size();
    final double[] cumDist = new double[n];
    for (int i = 1; i < n; i++) {
      cumDist[i] =
          cumDist[i - 1]
              + poses.get(i).getTranslation().getDistance(poses.get(i - 1).getTranslation());
    }
    final double totalLength = (n > 0) ? cumDist[n - 1] : 0.0;
    DoubleSupplier safeDtSupplier =
        (loopPeriodSecSupplier != null) ? loopPeriodSecSupplier : () -> 0.020;
    Supplier<Pose2d> safePoseSupplier = (poseSupplier != null) ? poseSupplier : () -> Pose2d.kZero;
    Consumer<ChassisSpeeds> safeVelConsumer =
        (robotRelativeVelocityConsumer != null) ? robotRelativeVelocityConsumer : speeds -> {};

    return new Command() {
      private double sMeters = 0.0;
      private double speedMps = 0.35;
      private final boolean[] eventFired = new boolean[eventStops.size()];

      {
        if (driveSubsystem != null) {
          addRequirements(driveSubsystem);
        }
      }

      @Override
      public void initialize() {
        sMeters = 0.0;
        speedMps = 0.35;
        for (int i = 0; i < eventFired.length; i++) {
          eventFired[i] = false;
        }
        Logger.recordOutput("Auto/ActivePath", pathName);
      }

      @Override
      public void execute() {
        if (n < 2 || totalLength < 1e-4) {
          safeVelConsumer.accept(new ChassisSpeeds());
          return;
        }
        double dt = Math.max(0.002, safeDtSupplier.getAsDouble());

        int segIdx = 0;
        while (segIdx + 1 < n - 1 && cumDist[segIdx + 1] < sMeters) {
          segIdx++;
        }
        double segLen = Math.max(1e-5, cumDist[segIdx + 1] - cumDist[segIdx]);
        double frac = MathUtil.clamp((sMeters - cumDist[segIdx]) / segLen, 0.0, 1.0);
        double waypointRelPos = ((segIdx + frac) / (double) (n - 1)) * numSegments;

        for (int e = 0; e < eventStops.size(); e++) {
          if (!eventFired[e] && waypointRelPos >= eventStops.get(e).waypointPos() - 0.02) {
            eventFired[e] = true;
            String cmdName = eventStops.get(e).commandName();
            Logger.recordOutput("Auto/LastEventMarker", cmdName);
            if (NamedCommands.hasCommand(cmdName)) {
              Command eventCmd = NamedCommands.getCommand(cmdName);
              eventCmd.initialize();
              eventCmd.execute();
              eventCmd.end(false);
            }
          }
        }

        Translation2d p0 = poses.get(segIdx).getTranslation();
        Translation2d p1 = poses.get(segIdx + 1).getTranslation();
        Translation2d dSeg = p1.minus(p0);
        double dNorm = Math.max(1e-5, dSeg.getNorm());
        double tx = dSeg.getX() / dNorm;
        double ty = dSeg.getY() / dNorm;

        double localMaxVel =
            (numSegments >= 4 && waypointRelPos >= 0.85 && waypointRelPos <= 3.60)
                ? Math.min(maxVel, 2.20)
                : maxVel;
        double remDist = Math.max(0.0, totalLength - sMeters);
        double brakeVel = Math.sqrt(2.0 * maxAccel * remDist);
        double targetSpeed = Math.min(localMaxVel, brakeVel);

        if (speedMps < targetSpeed) {
          speedMps = Math.min(targetSpeed, speedMps + maxAccel * dt);
        } else {
          speedMps = Math.max(targetSpeed, speedMps - maxAccel * dt);
        }
        sMeters = Math.min(totalLength, sMeters + Math.max(0.15, speedMps) * dt);

        int nextSeg = segIdx;
        while (nextSeg + 1 < n - 1 && cumDist[nextSeg + 1] < sMeters) {
          nextSeg++;
        }
        double nextSegLen = Math.max(1e-5, cumDist[nextSeg + 1] - cumDist[nextSeg]);
        double nextFrac = MathUtil.clamp((sMeters - cumDist[nextSeg]) / nextSegLen, 0.0, 1.0);
        Translation2d targetTranslation =
            poses
                .get(nextSeg)
                .getTranslation()
                .interpolate(poses.get(nextSeg + 1).getTranslation(), nextFrac);
        Rotation2d targetHeading = interpolateHeading(rotStops, waypointRelPos);

        Pose2d currentPose = safePoseSupplier.get();
        double vxCmd = tx * speedMps + 3.2 * (targetTranslation.getX() - currentPose.getX());
        double vyCmd = ty * speedMps + 3.2 * (targetTranslation.getY() - currentPose.getY());
        double cmdMag = Math.hypot(vxCmd, vyCmd);
        if (cmdMag > maxVel) {
          vxCmd *= (maxVel / cmdMag);
          vyCmd *= (maxVel / cmdMag);
        }

        double yawErr =
            MathUtil.angleModulus(targetHeading.minus(currentPose.getRotation()).getRadians());
        double omegaCmd =
            MathUtil.clamp(yawErr * 5.5, -maxAngularSpeedRadPerSec, maxAngularSpeedRadPerSec);

        safeVelConsumer.accept(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                vxCmd, vyCmd, omegaCmd, currentPose.getRotation()));
      }

      @Override
      public boolean isFinished() {
        if (n < 2 || totalLength < 1e-4) {
          return true;
        }
        double endDist =
            safePoseSupplier.get().getTranslation().getDistance(poses.get(n - 1).getTranslation());
        return sMeters >= totalLength - 0.02 && endDist < END_TOLERANCE_METERS;
      }

      @Override
      public void end(boolean interrupted) {
        stopOutputsAction.run();
      }
    };
  }

  private static String readPathJson(String pathName) {
    try {
      Path deployPath =
          Filesystem.getDeployDirectory()
              .toPath()
              .resolve("pathplanner/paths/" + pathName + ".path");
      if (Files.exists(deployPath)) {
        return Files.readString(deployPath, StandardCharsets.UTF_8);
      }
      Path localPath = Paths.get("src/main/deploy/pathplanner/paths/" + pathName + ".path");
      if (Files.exists(localPath)) {
        return Files.readString(localPath, StandardCharsets.UTF_8);
      }
    } catch (Exception e) {
      DriverStation.reportWarning(
          "SafeAutoBuilder: failed to read raw path JSON for '" + pathName + "': " + e.getMessage(),
          false);
    }
    return "";
  }

  private static int countWaypoints(String json) {
    int count = 0;
    int idx = 0;
    while ((idx = json.indexOf("\"anchor\"", idx)) >= 0) {
      count++;
      idx += 8;
    }
    return Math.max(2, count);
  }

  private static final Pattern LOCAL_ORIGIN_FOLDER_PATTERN =
      Pattern.compile("\"folder\"\\s*:\\s*\"LocalOrigin\"");

  private static boolean isLocalOriginPath(String json) {
    return json != null && LOCAL_ORIGIN_FOLDER_PATTERN.matcher(json).find();
  }

  private static Pose2d transformPoseForFrame(
      Pose2d wallBluePose, FieldFrame frame, boolean localOrigin) {
    return localOrigin ? wallBluePose : frame.fromWallBlue(wallBluePose);
  }

  private static Rotation2d transformRotationForFrame(
      Rotation2d wallBlueRot, FieldFrame frame, boolean localOrigin) {
    if (localOrigin || frame.coordinateSystem() == CoordinateSystem.WALL_BLUE_2026) {
      return wallBlueRot;
    }
    return wallBlueRot.plus(Rotation2d.kPi);
  }

  private static List<Pose2d> transformPathPosesForFrame(
      List<Pose2d> rawPoses, FieldFrame frame, boolean localOrigin) {
    if (localOrigin || frame.coordinateSystem() == CoordinateSystem.WALL_BLUE_2026) {
      return rawPoses;
    }
    List<Pose2d> transformed = new ArrayList<>(rawPoses.size());
    for (Pose2d pose : rawPoses) {
      transformed.add(frame.fromWallBlue(pose));
    }
    return transformed;
  }

  private static List<PathRotationStop> parseRotationStops(
      String json,
      int numSegments,
      Rotation2d startRot,
      Rotation2d endRot,
      FieldFrame frame,
      boolean localOrigin,
      boolean flipForRed) {
    List<PathRotationStop> stops = new ArrayList<>();
    stops.add(new PathRotationStop(0.0, startRot));
    Pattern p =
        Pattern.compile(
            "\"waypointRelativePos\"\\s*:\\s*([0-9.]+)\\s*,\\s*\"rotationDegrees\"\\s*:\\s*([-0-9.]+)");
    Matcher m = p.matcher(json);
    while (m.find()) {
      double pos = Double.parseDouble(m.group(1));
      double deg = Double.parseDouble(m.group(2));
      Rotation2d stopRot = Rotation2d.fromDegrees(deg);
      if (flipForRed) {
        stopRot = stopRot.plus(Rotation2d.kPi);
      }
      stops.add(new PathRotationStop(pos, transformRotationForFrame(stopRot, frame, localOrigin)));
    }
    stops.add(new PathRotationStop(numSegments, endRot));
    return stops;
  }

  private static List<PathEventStop> parseEventStops(String json) {
    List<PathEventStop> events = new ArrayList<>();
    int markerIdx = json.indexOf("\"eventMarkers\"");
    if (markerIdx < 0) {
      return events;
    }
    String sub = json.substring(markerIdx);
    Pattern p =
        Pattern.compile(
            "\"name\"\\s*:\\s*\"([^\"]+)\"\\s*,\\s*\"waypointRelativePos\"\\s*:\\s*([0-9.]+)");
    Matcher m = p.matcher(sub);
    while (m.find()) {
      events.add(new PathEventStop(Double.parseDouble(m.group(2)), m.group(1)));
    }
    return events;
  }

  private static Rotation2d interpolateHeading(List<PathRotationStop> stops, double waypointPos) {
    if (stops.isEmpty()) {
      return Rotation2d.kZero;
    }
    for (int i = 0; i + 1 < stops.size(); i++) {
      PathRotationStop s0 = stops.get(i);
      PathRotationStop s1 = stops.get(i + 1);
      if (waypointPos >= s0.waypointPos() && waypointPos <= s1.waypointPos()) {
        double span = Math.max(1e-4, s1.waypointPos() - s0.waypointPos());
        double t = MathUtil.clamp((waypointPos - s0.waypointPos()) / span, 0.0, 1.0);
        return s0.rotation().interpolate(s1.rotation(), t);
      }
    }
    return stops.get(stops.size() - 1).rotation();
  }
}
