package frc.robot.autos;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.lib.commands.DriveToPose;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.FieldProfile;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.util.SafeAutoBuilder.GuardedPath;
import frc.lib.vision.Vision;
import frc.robot.RobotContainer;
import frc.robot.Superstructure;
import frc.robot.Superstructure.State;
import frc.robot.util.ShotCalculator;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;

/**
 * Pure WPILib Autonomous {@link Command} Definitions for {@code Flux-RoboRIO-2027} ({@code FUEL}).
 *
 * <p>Provides:
 *
 * <ol>
 *   <li>{@link #createStudentDefaultAuto(Drive, Superstructure, ShotCalculator)} — Student starter
 *       autonomous routine (rendered by {@code ./gradlew renderAuto}) where students build and
 *       visualize their own 2026 autonomous routine.
 *   <li><b>Track A (Fixed Code Moves):</b> {@link #createFixedMovesExampleAuto}, {@link
 *       #createExampleSquareCircleAndShootAuto}, and {@link #createCustomFieldMultiWaypointAuto}
 *       demonstrating relative moves ({@link #driveRelative}), timed velocity moves ({@link
 *       #driveTimedVelocity}), loop-counted waits ({@link #waitLoopSeconds}), field-pose PID
 *       ({@link DriveToPose}), and {@link SafeAutoBuilder} + {@link FieldFrame} multi-waypoint
 *       cruising.
 *   <li><b>Track B (PathPlanner {@code .path} Moves):</b> {@link #createFullCyclePathPlannerAuto},
 *       {@link #createHubToDepotShowcaseAuto}, {@link #createHubToDepotAuto}, {@link
 *       #createLeftToDepotAuto}, and {@link #createRightToDepotAuto} demonstrating trusted
 *       placement and guarded single/multi-path {@link Drive#followPathCommand(String)} chaining
 *       across {@code "Hub to Depot"}, {@code "Left to Depot"}, {@code "Right to Depot"}, and
 *       {@code "Collect"}.
 * </ol>
 */
public final class StudentAutoRoutines {
  public static final String DEFAULT_STUDENT_AUTO_NAME =
      "STUDENT: Left-Right-Left-Shoot Autonomous";
  public static final String FIXED_MOVES_AUTO_NAME = "EXAMPLE: 2026 Fixed Code Moves + Hub Shoot";
  public static final String FULL_CYCLE_PATHPLANNER_AUTO_NAME =
      "EXAMPLE: 2026 PathPlanner 2-Path (Hub to Depot + Collect)";
  public static final String HUB_TO_DEPOT_SHOWCASE_AUTO_NAME =
      "EXAMPLE: 2026 Hub to Depot + Wing 3-Volley";
  public static final String HUB_TO_DEPOT_AUTO_NAME = "EXAMPLE: 2026 Hub to Depot 2-Volley";
  public static final String LEFT_TO_DEPOT_AUTO_NAME = "EXAMPLE: 2026 Left to Depot 2-Volley";
  public static final String RIGHT_TO_DEPOT_AUTO_NAME = "EXAMPLE: 2026 Right to Depot 2-Volley";
  public static final String EXAMPLE_AUTO_NAME = "EXAMPLE: 2026 Wing Square, Circle & Shoot";
  public static final String CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME =
      "EXAMPLE: M3.4 Custom-Field Multi-Waypoint Auto";
  public static final String BRINGUP_FORWARD_RETURN_AUTO_NAME = "Bring-Up: 2.0m Forward & Return";
  public static final String BRINGUP_BOX_AUTO_NAME = "Bring-Up: 1.5m Box (4x 90deg Turns)";
  public static final String BRINGUP_STRAFE_SPIN_AUTO_NAME = "Bring-Up: 1.5m Strafe & 360deg Spin";

  public static final double CUSTOM_WAYPOINT_CRUISE_SPEED_MPS = 2.0;
  public static final double BRINGUP_MAX_LINEAR_SPEED_MPS = 1.5;
  public static final double BRINGUP_MAX_ANGULAR_SPEED_RAD_PER_SEC = 2.5;

  private StudentAutoRoutines() {}

  private static void prepShortRangeFromTable(
      Superstructure superstructure, ShotCalculator shotCalculator) {
    ShotSolution preset = shotCalculator.getShortRangePreset();
    superstructure.prepShot(preset.shooterRps(), preset.hoodRotations());
  }

  private static void prepMidRangeFromTable(
      Superstructure superstructure, ShotCalculator shotCalculator) {
    ShotSolution preset = shotCalculator.getMidRangePreset();
    superstructure.prepShot(preset.shooterRps(), preset.hoodRotations());
  }

  /**
   * Default Student 2026 Autonomous Routine (rendered by {@code ./gradlew renderAuto}).
   *
   * <p>Starts at {@code (3.10m, 4.05m, 0°)} in front of the 2026 Blue Hub so students can build and
   * visualize their own 15-second autonomous routine.
   */
  public static Command createStudentDefaultAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  drive.setPose(
                      drive.getFieldFrame().forAlliance(new Pose2d(3.10, 4.05, Rotation2d.kZero)));
                  prepShortRangeFromTable(superstructure, shotCalculator);
                },
                drive,
                superstructure),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 2.0),
            Commands.runOnce(() -> superstructure.requestState(State.INTAKING), superstructure),
            driveRelative(drive, 0.0, 0.0, -90.0, 2.0),
            driveRelative(drive, 2.0, 0.0, 0.0, 3.0),
            driveRelative(drive, 0.0, 0.0, 180.0, 2.0),
            driveRelative(drive, 4.0, 0.0, 0.0, 4.0),
            driveRelative(drive, 0.0, 0.0, -90.0, 2.0),
            driveRelative(drive, 0.0, -2.0, 0.0, 3.0),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 4.0),
            Commands.runOnce(() -> superstructure.requestState(State.IDLE), superstructure))
        .withName(DEFAULT_STUDENT_AUTO_NAME);
  }

  /**
   * Track A Reference Example (Fixed Code Moves — zero PathPlanner files or field coordinates
   * needed): fires the 3-ball preload volley, uses {@link #driveRelative}, {@link
   * #waitLoopSeconds}, and {@link #driveTimedVelocity} to collect South Wing {@code FUEL} balls,
   * turns back toward the Blue Hub, and fires the collected volley.
   */
  public static Command createFixedMovesExampleAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  drive.setPose(
                      drive.getFieldFrame().forAlliance(new Pose2d(3.10, 4.05, Rotation2d.kZero)));
                  prepShortRangeFromTable(superstructure, shotCalculator);
                },
                drive,
                superstructure),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 2.0),
            Commands.runOnce(() -> superstructure.requestState(State.INTAKING), superstructure),
            driveRelative(drive, -0.30, -0.80, 0.0, 1.8),
            waitLoopSeconds(0.25, drive.getLoopPeriodSeconds()),
            driveRelative(drive, 0.0, 0.0, -90.0, 1.2),
            driveRelative(drive, 0.70, 0.0, 0.0, 1.6),
            driveTimedVelocity(drive, -0.80, 0.0, 0.0, 0.8),
            driveRelative(drive, 0.0, 0.0, 90.0, 1.2),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 2.6),
            Commands.runOnce(() -> superstructure.requestState(State.IDLE), superstructure))
        .withName(FIXED_MOVES_AUTO_NAME);
  }

  private record DepotRoute(
      String name, String path, double preloadSec, double pathSec, double volleySec) {}

  private static final DepotRoute FULL_CYCLE =
      new DepotRoute(FULL_CYCLE_PATHPLANNER_AUTO_NAME, "Hub to Depot", 1.8, 5.2, 2.0);
  private static final DepotRoute SHOWCASE =
      new DepotRoute(HUB_TO_DEPOT_SHOWCASE_AUTO_NAME, "Hub to Depot", 2.0, 5.4, 2.4);
  private static final DepotRoute HUB =
      new DepotRoute(HUB_TO_DEPOT_AUTO_NAME, "Hub to Depot", 2.2, 5.8, 2.6);
  private static final DepotRoute LEFT =
      new DepotRoute(LEFT_TO_DEPOT_AUTO_NAME, "Left to Depot", 2.2, 6.2, 2.6);
  private static final DepotRoute RIGHT =
      new DepotRoute(RIGHT_TO_DEPOT_AUTO_NAME, "Right to Depot", 2.2, 6.8, 2.6);

  /** Track B: start at the Hub, return from the Depot, fire, then follow Collect. */
  public static Command createFullCyclePathPlannerAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return depotAuto(FULL_CYCLE, drive, superstructure, shotCalculator, null);
  }

  /** Full 3-Volley {@code "Hub to Depot"} + South Wing Shoot-on-the-Move showcase routine. */
  public static Command createHubToDepotShowcaseAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return depotAuto(SHOWCASE, drive, superstructure, shotCalculator, null);
  }

  /** Focused 2-Volley {@code "Hub to Depot"} reference routine. */
  public static Command createHubToDepotAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return depotAuto(HUB, drive, superstructure, shotCalculator, null);
  }

  /** Left-Start 2-Volley {@code "Left to Depot"} reference routine. */
  public static Command createLeftToDepotAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return depotAuto(LEFT, drive, superstructure, shotCalculator, null);
  }

  /** Right-Start 2-Volley {@code "Right to Depot"} reference routine. */
  public static Command createRightToDepotAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return depotAuto(RIGHT, drive, superstructure, shotCalculator, null);
  }

  private static Command depotAuto(
      DepotRoute route,
      Drive drive,
      Superstructure ss,
      ShotCalculator shots,
      PreMatchCalibrator calibration) {
    GuardedPath depot = drive.followPathCommand(route.path()).requireArrivalWithin(route.pathSec());
    // Collect takes 6.16 s at 20 ms in simulation. Leave braking margin within the 15 s run.
    GuardedPath collect =
        route == FULL_CYCLE ? drive.followPathCommand("Collect").requireArrivalWithin(6.5) : null;
    Command afterDepot = createAimAndShootHubCommand(drive, ss, shots, route.volleySec());
    if (collect != null) {
      afterDepot = afterDepot.andThen(collect);
    } else if (route == SHOWCASE) {
      Supplier<Pose2d> target =
          () ->
              drive
                  .getFieldFrame()
                  .forAlliance(new Pose2d(2.55, 2.55, Rotation2d.fromDegrees(40.0)));
      GuardedPath wing =
          SafeAutoBuilder.wrap(
                  new DriveToPose(drive, target, () -> true),
                  () -> List.of(drive.getPose(), target.get()),
                  drive.getMaxLinearSpeedMps(),
                  drive::getPose,
                  drive::getChassisSpeeds,
                  drive::stopOutputs,
                  SafeAutoBuilder.Limits.DEFAULT,
                  drive::getLoopPeriodSeconds,
                  drive::getFieldFrame,
                  drive::wasGeofenceBlockedLastCommand,
                  drive::getLastGeofenceBlockReason)
              .requireArrivalWithin(2.2);
      afterDepot =
          afterDepot.andThen(
              Commands.runOnce(() -> ss.requestState(State.INTAKING), ss),
              wing.andThenOnSuccess(
                  createShootOnTheMoveCircleCommand(drive, ss, shots, 0.80, 3.0)));
    }

    Runnable stop =
        () -> {
          drive.stopOutputs();
          ss.requestState(State.IDLE);
        };
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  if (route == LEFT || route == RIGHT) {
                    prepMidRangeFromTable(ss, shots);
                  } else {
                    prepShortRangeFromTable(ss, shots);
                  }
                },
                ss),
            createAimAndShootHubCommand(drive, ss, shots, route.preloadSec()),
            depot.andThenOnSuccess(afterDepot))
        .onlyIf(() -> {
          stop.run();
          return acceptsDepotStart(drive, route, calibration, depot, collect);
        })
        .finallyDo(stop)
        .withName(route.name());
  }

  private static boolean acceptsDepotStart(
      Drive drive,
      DepotRoute route,
      PreMatchCalibrator calibration,
      GuardedPath depot,
      GuardedPath collect) {
    // Validate both files before the preload. Each leg checks the live pose again when it starts.
    if (collect != null
        && !collect.acceptsStart(drive.getPathStartingPose("Collect").orElse(null))) {
      return false;
    }
    Pose2d measured = drive.getPose();
    if (calibration == null && RobotBase.isSimulation()) {
      if (measured.getTranslation().getNorm() == 0.0
          && drive.getLastVisionSightTimestampSec() < 0.0) {
        Pose2d mark = drive.getPathStartingPose(route.path()).orElse(null);
        if (!depot.acceptsStart(mark)) {
          return false;
        }
        drive.setPose(mark);
        return true;
      }
    } else {
      double nowSec = Vision.currentTimestampSec();
      Pose2d fix = calibration == null ? null : calibration.getFreshStartPose(nowSec).orElse(null);
      if (fix == null) {
        String detail =
            calibration == null
                ? "no vision calibration configured"
                : calibration.describeStartBlockReason(nowSec);
        SafeAutoBuilder.reportBlockedStart(
            "Depot route blocked: "
                + (detail.isEmpty() ? "needs fresh stationary vision calibration" : detail));
        return false;
      }
      if (!depot.acceptsStart(fix)) {
        return false;
      }
    }
    return depot.acceptsStart(measured);
  }

  /** Reference Example Autonomous Routine on the 2026 REBUILT field. */
  public static Command createExampleSquareCircleAndShootAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    double dtSec = drive.getLoopPeriodSeconds();
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  drive.setPose(
                      drive.getFieldFrame().forAlliance(new Pose2d(2.0, 2.6, Rotation2d.kZero)));
                  superstructure.requestState(State.INTAKING);
                },
                drive,
                superstructure),
            SafeAutoBuilder.withLoopTimeout(
                new DriveToPose(
                    drive,
                    () -> drive.getFieldFrame().forAlliance(new Pose2d(3.3, 2.6, Rotation2d.kZero)),
                    () -> true),
                2.0,
                dtSec),
            SafeAutoBuilder.withLoopTimeout(
                new DriveToPose(
                    drive,
                    () ->
                        drive
                            .getFieldFrame()
                            .forAlliance(new Pose2d(3.3, 5.3, Rotation2d.fromDegrees(90.0))),
                    () -> true),
                2.2,
                dtSec),
            SafeAutoBuilder.withLoopTimeout(
                new DriveToPose(
                    drive,
                    () ->
                        drive
                            .getFieldFrame()
                            .forAlliance(new Pose2d(1.8, 5.3, Rotation2d.fromDegrees(180.0))),
                    () -> true),
                2.0,
                dtSec),
            SafeAutoBuilder.withLoopTimeout(
                new DriveToPose(
                    drive,
                    () ->
                        drive.getFieldFrame().forAlliance(new Pose2d(2.1, 4.21, Rotation2d.kZero)),
                    () -> true),
                2.0,
                dtSec),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 2.4),
            createShootOnTheMoveCircleCommand(drive, superstructure, shotCalculator, 0.85, 4.4),
            Commands.runOnce(() -> superstructure.requestState(State.IDLE), superstructure))
        .withName(EXAMPLE_AUTO_NAME);
  }

  /**
   * M3.4 Custom-Field Multi-Waypoint Autonomous Routine ({@code 1.5-2.5 m/s} cruise, wrapped in
   * {@link SafeAutoBuilder} + {@link FieldFrame}): dynamically builds an alliance-aware or
   * custom-arena-bounded 4-waypoint circuit inside {@code drive.getFieldFrame()}, enforces {@code
   * SafeAutoBuilder} pre-flight/runtime bounds and speed/collision guards, and finishes cleanly in
   * {@link State#IDLE}.
   */
  public static Command createCustomFieldMultiWaypointAuto(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return createCustomFieldMultiWaypointAuto(
        drive, superstructure, shotCalculator, List.of(), CUSTOM_WAYPOINT_CRUISE_SPEED_MPS);
  }

  /**
   * Parameterized M3.4 multi-waypoint autonomous routine validating {@code waypoints} against
   * {@link SafeAutoBuilder} and {@code drive::getFieldFrame} while cruising strictly within {@code
   * [1.5, 2.5] m/s}.
   */
  public static Command createCustomFieldMultiWaypointAuto(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      List<Pose2d> waypoints,
      double cruiseSpeedMps) {
    return createCustomFieldMultiWaypointAuto(
        drive, superstructure, shotCalculator, waypoints, cruiseSpeedMps, null);
  }

  /** On hardware the caller must provide the active pre-match calibration. */
  public static Command createCustomFieldMultiWaypointAuto(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      List<Pose2d> waypoints,
      double cruiseSpeedMps,
      PreMatchCalibrator calibration) {
    List<Pose2d> route = waypoints == null ? List.of() : new ArrayList<>(waypoints);
    return Commands.defer(
            () ->
                startCustomCircuit(
                    drive,
                    superstructure,
                    shotCalculator,
                    route.isEmpty()
                        ? resolveDefaultCustomFieldWaypoints(drive.getFieldFrame())
                        : route,
                    cruiseSpeedMps,
                    calibration),
            Set.of(drive, superstructure))
        .withName(CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME);
  }

  private static Command startCustomCircuit(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      List<Pose2d> safeWaypoints,
      double cruiseSpeedMps,
      PreMatchCalibrator calibration) {
    double clampedCruiseMps = MathUtil.clamp(cruiseSpeedMps, 1.5, 2.5);
    Runnable stop =
        () -> {
          drive.stopOutputs();
          superstructure.requestState(State.IDLE);
        };
    stop.run();
    Pose2d measured = drive.getPose();
    boolean placeSim =
        calibration == null
            && RobotBase.isSimulation()
            && measured.getTranslation().getNorm() == 0.0
            && drive.getLastVisionSightTimestampSec() < 0.0;
    Pose2d start = placeSim ? safeWaypoints.get(0) : measured;
    var follower = new WaypointCruise(drive, safeWaypoints, clampedCruiseMps);
    if (!follower.acceptsStart(start, calibration)) {
      return Commands.none();
    }
    boolean[] simPlaced = {!placeSim};
    Command circuit =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  if (placeSim) {
                    drive.setPose(start);
                    simPlaced[0] = true;
                  }
                  prepShortRangeFromTable(superstructure, shotCalculator);
                },
                drive,
                superstructure),
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 1.8),
            Commands.runOnce(() -> superstructure.requestState(State.INTAKING), superstructure),
            follower,
            createAimAndShootHubCommand(drive, superstructure, shotCalculator, 2.2));
    // An interrupted child counts as finished in a sequence. Guard the sequence itself so a
    // cancelled follower cannot advance to the final shot.
    Command guardedCircuit =
        SafeAutoBuilder.wrap(
            circuit,
            () -> safeWaypoints,
            clampedCruiseMps,
            () -> simPlaced[0] ? drive.getPose() : start,
            drive::getChassisSpeeds,
            drive::stopOutputs,
            SafeAutoBuilder.Limits.DEFAULT,
            drive::getLoopPeriodSeconds,
            drive::getFieldFrame,
            () -> drive.wasGeofenceBlockedLastCommand() || follower.timedOut(),
            () ->
                drive.wasGeofenceBlockedLastCommand()
                    ? drive.getLastGeofenceBlockReason()
                    : "Waypoint timed out");
    return guardedCircuit.finallyDo(stop);
  }

  /** Resolves safe interior waypoints for either a full/half field or bounded custom/shop arena. */
  public static List<Pose2d> resolveDefaultCustomFieldWaypoints(FieldFrame frame) {
    FieldFrame active = (frame != null) ? frame : FieldPositions.getActiveFrame();
    if (active.effectiveFieldProfile() == FieldProfile.SHOP_5X3) {
      double cx = 0.5 * (active.shopMinX() + active.shopMaxX());
      double cy = 0.5 * (active.shopMinY() + active.shopMaxY());
      double halfSpanX = Math.max(0.35, (active.shopLengthMeters() * 0.5) - 0.90);
      double halfSpanY = Math.max(0.30, (active.shopWidthMeters() * 0.5) - 0.90);
      return List.of(
          new Pose2d(cx - halfSpanX * 0.6, cy, Rotation2d.kZero),
          new Pose2d(cx + halfSpanX * 0.6, cy + halfSpanY * 0.6, Rotation2d.fromDegrees(45.0)),
          new Pose2d(cx + halfSpanX * 0.6, cy - halfSpanY * 0.6, Rotation2d.fromDegrees(-45.0)),
          new Pose2d(cx - halfSpanX * 0.6, cy, Rotation2d.kZero));
    }
    List<Pose2d> bluePoses =
        List.of(
            new Pose2d(3.10, 4.05, Rotation2d.kZero),
            new Pose2d(2.35, 5.55, Rotation2d.fromDegrees(120.0)),
            new Pose2d(1.65, 3.05, Rotation2d.fromDegrees(-60.0)),
            new Pose2d(2.85, 3.85, Rotation2d.kZero));
    List<Pose2d> resolved = new ArrayList<>(bluePoses.size());
    for (Pose2d p : bluePoses) {
      resolved.add(active.forAlliance(p));
    }
    return resolved;
  }

  /**
   * Returns all named 2026 autonomous routines registered for {@code Auto/Chooser} and {@code
   * ./gradlew renderAuto -Pauto="<name>"}.
   */
  public static Map<String, Command> createNamedAutos(
      Drive drive, Superstructure superstructure, ShotCalculator shotCalculator) {
    return createNamedAutos(drive, superstructure, shotCalculator, null);
  }

  public static Map<String, Command> createNamedAutos(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      PreMatchCalibrator calibration) {
    Map<String, Command> autos = new LinkedHashMap<>();
    autos.put(
        DEFAULT_STUDENT_AUTO_NAME, createStudentDefaultAuto(drive, superstructure, shotCalculator));
    autos.put(
        FIXED_MOVES_AUTO_NAME, createFixedMovesExampleAuto(drive, superstructure, shotCalculator));
    for (DepotRoute route : List.of(FULL_CYCLE, SHOWCASE, HUB, LEFT, RIGHT)) {
      autos.put(route.name(), depotAuto(route, drive, superstructure, shotCalculator, calibration));
    }
    autos.put(
        EXAMPLE_AUTO_NAME,
        createExampleSquareCircleAndShootAuto(drive, superstructure, shotCalculator));
    autos.put(
        CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME,
        createCustomFieldMultiWaypointAuto(
            drive,
            superstructure,
            shotCalculator,
            List.of(),
            CUSTOM_WAYPOINT_CRUISE_SPEED_MPS,
            calibration));
    return autos;
  }

  /**
   * Returns short, relative-odometry bring-up autonomous routines for 0-camera chassis ({@code
   * CHASSIS_3}). Every routine anchors to the live starting pose (zero field coordinates), caps
   * speed to {@value #BRINGUP_MAX_LINEAR_SPEED_MPS} m/s / {@value
   * #BRINGUP_MAX_ANGULAR_SPEED_RAD_PER_SEC} rad/s, returns to its origin, and is blocked on FMS.
   */
  public static Map<String, Command> createChassisBringupAutos(Drive drive) {
    Map<String, Command> autos = new LinkedHashMap<>();
    autos.put(BRINGUP_FORWARD_RETURN_AUTO_NAME, createBringupForwardReturnAuto(drive));
    autos.put(BRINGUP_BOX_AUTO_NAME, createBringupBoxAuto(drive));
    autos.put(BRINGUP_STRAFE_SPIN_AUTO_NAME, createBringupStrafeSpinAuto(drive));
    return autos;
  }

  /** Drives +2.0 m forward from the live starting pose, pauses 0.5 s, and returns to origin. */
  public static Command createBringupForwardReturnAuto(Drive drive) {
    double dtSec = drive.getLoopPeriodSeconds();
    Pose2d[] origin = {Pose2d.kZero};
    return guardBringupAgainstFms(
        Commands.sequence(
            Commands.runOnce(() -> origin[0] = drive.getPose(), drive),
            driveFromOrigin(drive, origin, 2.0, 0.0, 0.0, 4.5),
            waitLoopSeconds(0.5, dtSec),
            driveFromOrigin(drive, origin, 0.0, 0.0, 0.0, 4.5)),
        drive,
        BRINGUP_FORWARD_RETURN_AUTO_NAME);
  }

  /** Traces a closed 1.5 m x 1.5 m box to robot-left with four 90 deg CCW turns back to origin. */
  public static Command createBringupBoxAuto(Drive drive) {
    Pose2d[] origin = {Pose2d.kZero};
    return guardBringupAgainstFms(
        Commands.sequence(
            Commands.runOnce(() -> origin[0] = drive.getPose(), drive),
            driveFromOrigin(drive, origin, 1.5, 0.0, 0.0, 3.5),
            driveFromOrigin(drive, origin, 1.5, 0.0, 90.0, 2.5),
            driveFromOrigin(drive, origin, 1.5, 1.5, 90.0, 3.5),
            driveFromOrigin(drive, origin, 1.5, 1.5, 180.0, 2.5),
            driveFromOrigin(drive, origin, 0.0, 1.5, 180.0, 3.5),
            driveFromOrigin(drive, origin, 0.0, 1.5, -90.0, 2.5),
            driveFromOrigin(drive, origin, 0.0, 0.0, -90.0, 3.5),
            driveFromOrigin(drive, origin, 0.0, 0.0, 0.0, 2.5)),
        drive,
        BRINGUP_BOX_AUTO_NAME);
  }

  /** Strafes +1.5 m left, completes a full 360 deg CCW spin in three 120 deg steps, and returns. */
  public static Command createBringupStrafeSpinAuto(Drive drive) {
    double dtSec = drive.getLoopPeriodSeconds();
    Pose2d[] origin = {Pose2d.kZero};
    // Three +120 deg legs avoid continuous-angle +/-180 deg branch-cut ambiguity on a 360 deg spin.
    return guardBringupAgainstFms(
        Commands.sequence(
            Commands.runOnce(() -> origin[0] = drive.getPose(), drive),
            driveFromOrigin(drive, origin, 0.0, 1.5, 0.0, 3.5),
            waitLoopSeconds(0.25, dtSec),
            driveFromOrigin(drive, origin, 0.0, 1.5, 120.0, 2.5),
            driveFromOrigin(drive, origin, 0.0, 1.5, -120.0, 2.5),
            driveFromOrigin(drive, origin, 0.0, 1.5, 0.0, 2.5),
            waitLoopSeconds(0.25, dtSec),
            driveFromOrigin(drive, origin, 0.0, 0.0, 0.0, 3.5)),
        drive,
        BRINGUP_STRAFE_SPIN_AUTO_NAME);
  }

  /**
   * Stops bring-up motion before inner {@code execute()} on the first FMS-attached tick and latches
   * until the next {@code initialize()} so a brief disconnect cannot resume motion mid-auto
   * (RR-09).
   */
  private static Command guardBringupAgainstFms(Command routine, Drive drive, String name) {
    boolean[] fmsBlocked = {false};
    boolean[] innerInitialized = {false};
    return new WrapperCommand(routine) {
      @Override
      public void initialize() {
        fmsBlocked[0] = DriverStation.isFMSAttached();
        innerInitialized[0] = false;
        if (fmsBlocked[0]) {
          drive.stopOutputs();
          return;
        }
        innerInitialized[0] = true;
        super.initialize();
      }

      @Override
      public void execute() {
        if (fmsBlocked[0]) {
          return;
        }
        if (DriverStation.isFMSAttached()) {
          fmsBlocked[0] = true;
          drive.stopOutputs();
          return;
        }
        super.execute();
      }

      @Override
      public boolean isFinished() {
        return fmsBlocked[0] || DriverStation.isFMSAttached() || super.isFinished();
      }

      @Override
      public void end(boolean interrupted) {
        if (innerInitialized[0]) {
          innerInitialized[0] = false;
          super.end(interrupted || fmsBlocked[0]);
        }
        drive.stopOutputs();
      }
    }.withName(name);
  }

  private static Command driveFromOrigin(
      Drive drive,
      Pose2d[] originRef,
      double forwardMeters,
      double leftMeters,
      double headingDegrees,
      double timeoutSeconds) {
    Transform2d offset =
        new Transform2d(forwardMeters, leftMeters, Rotation2d.fromDegrees(headingDegrees));
    return SafeAutoBuilder.withLoopTimeout(
        new DriveToPose(
            drive,
            () -> originRef[0].plus(offset),
            () -> true,
            BRINGUP_MAX_LINEAR_SPEED_MPS,
            BRINGUP_MAX_ANGULAR_SPEED_RAD_PER_SEC),
        timeoutSeconds,
        drive.getLoopPeriodSeconds());
  }

  /**
   * Closed-loop relative swerve move from the robot's current pose at step start (forward {@code
   * +X} meters, left {@code +Y} meters, turn {@code +CCW} degrees in robot coordinates), finishing
   * when within {@code 3 cm / 1.5°} or after {@code timeoutSeconds}.
   */
  public static Command driveRelative(
      Drive drive,
      double forwardMeters,
      double leftMeters,
      double turnDegrees,
      double timeoutSeconds) {
    final Pose2d[] goalPose = {Pose2d.kZero};
    Transform2d delta =
        new Transform2d(forwardMeters, leftMeters, Rotation2d.fromDegrees(turnDegrees));
    return SafeAutoBuilder.withLoopTimeout(
        new DriveToPose(drive, () -> goalPose[0], () -> true)
            .beforeStarting(() -> goalPose[0] = drive.getPose().plus(delta)),
        timeoutSeconds,
        drive.getLoopPeriodSeconds());
  }

  /**
   * Open-loop timed robot-relative velocity move ({@code vxRobotMps} forward, {@code vyRobotMps}
   * left, {@code omegaDegPerSec} counter-clockwise) for {@code durationSeconds}, stopping cleanly
   * at the end.
   */
  public static Command driveTimedVelocity(
      Drive drive,
      double vxRobotMps,
      double vyRobotMps,
      double omegaDegPerSec,
      double durationSeconds) {
    ChassisSpeeds speeds =
        new ChassisSpeeds(vxRobotMps, vyRobotMps, Math.toRadians(omegaDegPerSec));
    return SafeAutoBuilder.withLoopTimeout(
            Commands.run(() -> drive.runVelocity(speeds), drive),
            durationSeconds,
            drive.getLoopPeriodSeconds())
        .finallyDo(drive::stopOutputs);
  }

  /** Pauses a command sequence for {@code durationSeconds} using deterministic loop counting. */
  public static Command waitLoopSeconds(double durationSeconds) {
    return SafeAutoBuilder.waitLoopSeconds(durationSeconds);
  }

  /**
   * Pauses a command sequence for {@code durationSeconds} parameterized on {@code loopPeriodSec}.
   */
  public static Command waitLoopSeconds(double durationSeconds, double loopPeriodSec) {
    return SafeAutoBuilder.waitLoopSeconds(durationSeconds, loopPeriodSec);
  }

  /**
   * Stationary Hub aiming and shooting command: aligns robot heading to {@link
   * ShotCalculator#calculate} and feeds {@code FUEL} game pieces once {@link
   * Superstructure#isReadyToFire()} is true.
   */
  public static Command createAimAndShootHubCommand(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      double durationSeconds) {
    final int[] loops = {0};
    final int[] maxLoops = {1};

    return Commands.run(
            () -> {
              Pose2d pose = drive.getPose();
              ChassisSpeeds fieldSpeeds =
                  ChassisSpeeds.fromRobotRelativeSpeeds(
                      drive.getChassisSpeeds(), pose.getRotation());
              ShotSolution sol =
                  shotCalculator.calculate(
                      pose,
                      fieldSpeeds,
                      drive.getFieldFrame().forAlliance(RobotContainer.HUB_TARGET_METERS));
              double yawErrRad =
                  MathUtil.angleModulus(
                      sol.driveAimHeading().minus(pose.getRotation()).getRadians());
              boolean inRange = shotCalculator.isInRange(sol.effectiveDistanceMeters());
              superstructure.applyShotSolution(sol, true, Math.abs(yawErrRad), inRange);

              double maxAngular = drive.getMaxAngularSpeedRadPerSec();
              double omegaCmd = MathUtil.clamp(yawErrRad * 6.5, -maxAngular, maxAngular);
              drive.runVelocity(new ChassisSpeeds(0.0, 0.0, omegaCmd));
              loops[0]++;
            },
            drive,
            superstructure)
        .beforeStarting(() -> {
          loops[0] = 0;
          double dtSec = Math.max(0.002, drive.getLoopPeriodSeconds());
          maxLoops[0] = Math.max(1, (int) Math.round(durationSeconds / dtSec));
        })
        .until(() -> loops[0] >= maxLoops[0])
        .finallyDo(() -> {
          drive.stopOutputs();
          superstructure.requestState(State.IDLE);
        });
  }

  /**
   * Drives a continuous 360° holonomic circle of radius {@code radiusMeters} while locking robot
   * heading onto the Hub with {@link ShotCalculator} Shoot-on-the-Move lead compensation and firing
   * {@code FUEL} balls.
   */
  public static Command createShootOnTheMoveCircleCommand(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      double radiusMeters,
      double durationSeconds) {
    final int[] loops = {0};
    final int[] maxLoops = {1};
    final double omegaOrbit = (2.0 * Math.PI) / Math.max(0.5, durationSeconds);
    final double tangentialSpeed = radiusMeters * omegaOrbit;

    return Commands.run(
            () -> {
              double dtSec = Math.max(0.002, drive.getLoopPeriodSeconds());
              double elapsedSec = loops[0] * dtSec;
              double angle = omegaOrbit * elapsedSec;
              double vxField = tangentialSpeed * Math.cos(angle);
              double vyField = -tangentialSpeed * Math.sin(angle);

              Pose2d pose = drive.getPose();
              ShotSolution sol =
                  shotCalculator.calculate(
                      pose,
                      new ChassisSpeeds(vxField, vyField, 0.0),
                      drive.getFieldFrame().forAlliance(RobotContainer.HUB_TARGET_METERS));
              double yawErrRad =
                  MathUtil.angleModulus(
                      sol.driveAimHeading().minus(pose.getRotation()).getRadians());
              boolean inRange = shotCalculator.isInRange(sol.effectiveDistanceMeters());
              superstructure.applyShotSolution(sol, true, Math.abs(yawErrRad), inRange);

              double maxAngular = drive.getMaxAngularSpeedRadPerSec();
              double omegaCmd =
                  MathUtil.clamp(
                      yawErrRad * 6.5 + sol.headingFeedforwardRadPerSec(), -maxAngular, maxAngular);

              drive.runVelocity(
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      vxField, vyField, omegaCmd, pose.getRotation()));
              loops[0]++;
            },
            drive,
            superstructure)
        .beforeStarting(() -> {
          loops[0] = 0;
          double dtSec = Math.max(0.002, drive.getLoopPeriodSeconds());
          maxLoops[0] = Math.max(1, (int) Math.round(durationSeconds / dtSec));
        })
        .until(() -> loops[0] >= maxLoops[0])
        .finallyDo(() -> {
          drive.stopOutputs();
          superstructure.requestState(State.IDLE);
        });
  }

  /**
   * Wraps {@code command} with a deterministic 50 Hz (20 ms) loop-count timeout via {@link
   * SafeAutoBuilder#withLoopTimeout(Command, double)}.
   */
  public static Command withLoopTimeout(Command command, double timeoutSeconds) {
    return SafeAutoBuilder.withLoopTimeout(command, timeoutSeconds);
  }
}
