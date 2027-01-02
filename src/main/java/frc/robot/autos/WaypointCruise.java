package frc.robot.autos;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.util.FieldFrame;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.vision.Vision;
import java.util.List;

/** Follows the custom circuit, distinguishing arrival from a timed-out leg. */
final class WaypointCruise extends Command {
  private final Drive drive;
  private final List<Pose2d> waypoints;
  private final double cruiseSpeedMps;
  private int target;
  private int loops;

  WaypointCruise(Drive drive, List<Pose2d> waypoints, double cruiseSpeedMps) {
    this.drive = drive;
    this.waypoints = waypoints;
    this.cruiseSpeedMps = cruiseSpeedMps;
    addRequirements(drive);
  }

  boolean acceptsStart(Pose2d start, PreMatchCalibrator calibration) {
    FieldFrame frame = drive.getFieldFrame();
    if (!validStart(frame, start)
        || waypoints.stream()
            .anyMatch(p -> p == null || !Double.isFinite(p.getRotation().getRadians()))) {
      SafeAutoBuilder.reportBlockedStart("Invalid custom route pose or start outside field bounds");
      return false;
    }
    if (calibration == null && RobotBase.isSimulation()) {
      return true;
    }
    double nowSec = Vision.currentTimestampSec();
    Pose2d fix = calibration == null ? null : calibration.getFreshStartPose(nowSec).orElse(null);
    if (!validStart(frame, fix)) {
      String detail =
          fix != null
              ? "vision fix is outside field bounds"
              : (calibration == null
                  ? "no vision calibration configured"
                  : calibration.describeStartBlockReason(nowSec));
      SafeAutoBuilder.reportBlockedStart(
          "Custom route blocked: "
              + (detail.isEmpty() ? "needs fresh stationary vision calibration" : detail));
      return false;
    }
    // The enclosing safety command separately checks the fused pose before any output.
    var check =
        SafeAutoBuilder.auditPath(
            waypoints, fix, cruiseSpeedMps, SafeAutoBuilder.Limits.DEFAULT, frame);
    if (!check.passed()) {
      SafeAutoBuilder.reportBlockedStart(check.statusMessage());
    }
    return check.passed();
  }

  private static boolean validStart(FieldFrame frame, Pose2d pose) {
    return pose != null
        && Double.isFinite(pose.getRotation().getRadians())
        && frame.isInsideField(
            pose.getX(), pose.getY(), SafeAutoBuilder.PATH_FIELD_INSET_MARGIN_METERS);
  }

  @Override
  public void initialize() {
    target = waypoints.size() > 1 ? 1 : 0;
    loops = 0;
  }

  @Override
  public void execute() {
    Pose2d current = drive.getPose();
    while (!isFinished()) {
      Pose2d goal = waypoints.get(target);
      double dx = goal.getX() - current.getX();
      double dy = goal.getY() - current.getY();
      double dist = Math.hypot(dx, dy);
      double heading =
          MathUtil.angleModulus(goal.getRotation().minus(current.getRotation()).getRadians());
      if (dist <= 0.14 && Math.abs(heading) <= Math.toRadians(8.0)) {
        target++;
        loops = 0;
        continue;
      }
      loops++;
      double speed =
          MathUtil.clamp(dist * 2.8, 0.35, Math.min(cruiseSpeedMps, drive.getMaxLinearSpeedMps()));
      double scale = dist > 1e-4 ? speed / dist : 0.0;
      double maxOmega = drive.getMaxAngularSpeedRadPerSec();
      double omega = MathUtil.clamp(heading * 4.5, -maxOmega, maxOmega);
      drive.runVelocity(
          ChassisSpeeds.fromFieldRelativeSpeeds(
              dx * scale, dy * scale, omega, current.getRotation()));
      return;
    }
  }

  boolean timedOut() {
    return loops >= 140;
  }

  @Override
  public boolean isFinished() {
    return target >= waypoints.size();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stopOutputs();
  }
}
