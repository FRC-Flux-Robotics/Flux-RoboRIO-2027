package frc.lib.commands;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.drive.Drive;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Field-space holonomic {@link ProfiledPIDController} alignment command (Team 3061 / 2910 pattern)
 * driving the robot smoothly to any target {@link Pose2d} using fused 250 Hz + vision odometry,
 * refreshing live runtime speed constraints on {@link #initialize()}, and always passing real
 * {@link Drive#getLastVisionSightAgeSec()} to {@link Drive#runFieldRelative}.
 */
public class DriveToPose extends Command {
  public static final double DEFAULT_POS_TOLERANCE_METERS = 0.03;
  public static final double DEFAULT_ANGLE_TOLERANCE_RAD = Math.toRadians(1.5);
  private static final double DEFAULT_MAX_LINEAR_ACCEL_MPS2 = 3.5;
  private static final double DEFAULT_MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = 16.0;

  private final Drive drive;
  private final Supplier<Pose2d> targetPoseSupplier;
  private final BooleanSupplier deadManHeldSupplier;
  private final double maxLinearSpeedCapMps;
  private final double maxAngularSpeedCapRadPerSec;

  private final ProfiledPIDController xController;
  private final ProfiledPIDController yController;
  private final ProfiledPIDController thetaController;
  private final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();

  private double lastConstraintLinearMps = Double.NaN;
  private double lastConstraintAngularRadPerSec = Double.NaN;

  public DriveToPose(Drive drive, Pose2d targetPose) {
    this(drive, () -> targetPose, () -> true, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
  }

  public DriveToPose(
      Drive drive, Supplier<Pose2d> targetPoseSupplier, BooleanSupplier deadManHeldSupplier) {
    this(
        drive,
        targetPoseSupplier,
        deadManHeldSupplier,
        Double.POSITIVE_INFINITY,
        Double.POSITIVE_INFINITY);
  }

  public DriveToPose(
      Drive drive,
      Supplier<Pose2d> targetPoseSupplier,
      BooleanSupplier deadManHeldSupplier,
      double maxLinearSpeedCapMps,
      double maxAngularSpeedCapRadPerSec) {
    this.drive = drive;
    this.targetPoseSupplier = targetPoseSupplier;
    this.deadManHeldSupplier = (deadManHeldSupplier != null) ? deadManHeldSupplier : () -> true;
    this.maxLinearSpeedCapMps =
        (Double.isFinite(maxLinearSpeedCapMps) && maxLinearSpeedCapMps > 0.0)
            ? maxLinearSpeedCapMps
            : Double.POSITIVE_INFINITY;
    this.maxAngularSpeedCapRadPerSec =
        (Double.isFinite(maxAngularSpeedCapRadPerSec) && maxAngularSpeedCapRadPerSec > 0.0)
            ? maxAngularSpeedCapRadPerSec
            : Double.POSITIVE_INFINITY;

    double maxV =
        Math.min(
            safeConstraintLinearSpeed(drive.getMaxLinearSpeedMps()), this.maxLinearSpeedCapMps);
    double maxOmega =
        Math.min(
            safeConstraintAngularSpeed(drive.getMaxAngularSpeedRadPerSec()),
            this.maxAngularSpeedCapRadPerSec);
    lastConstraintLinearMps = maxV;
    lastConstraintAngularRadPerSec = maxOmega;

    xController =
        new ProfiledPIDController(
            3.2, 0.0, 0.12, new TrapezoidProfile.Constraints(maxV, DEFAULT_MAX_LINEAR_ACCEL_MPS2));
    yController =
        new ProfiledPIDController(
            3.2, 0.0, 0.12, new TrapezoidProfile.Constraints(maxV, DEFAULT_MAX_LINEAR_ACCEL_MPS2));
    thetaController =
        new ProfiledPIDController(
            5.0,
            0.0,
            0.20,
            new TrapezoidProfile.Constraints(maxOmega, DEFAULT_MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ));
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    xController.setTolerance(DEFAULT_POS_TOLERANCE_METERS);
    yController.setTolerance(DEFAULT_POS_TOLERANCE_METERS);
    thetaController.setTolerance(DEFAULT_ANGLE_TOLERANCE_RAD);

    addRequirements(drive);
  }

  private static double safeConstraintLinearSpeed(double runtimeMaxLinearMps) {
    double safe =
        (Double.isFinite(runtimeMaxLinearMps) && runtimeMaxLinearMps > 0.0)
            ? runtimeMaxLinearMps
            : Drive.MIN_LINEAR_SPEED_MPS;
    return Math.max(Drive.MIN_LINEAR_SPEED_MPS, safe * 0.85);
  }

  private static double safeConstraintAngularSpeed(double runtimeMaxAngularRadPerSec) {
    double safe =
        (Double.isFinite(runtimeMaxAngularRadPerSec) && runtimeMaxAngularRadPerSec > 0.0)
            ? runtimeMaxAngularRadPerSec
            : Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC;
    return Math.max(Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC, safe * 0.85);
  }

  private void refreshConstraints() {
    double maxV =
        Math.min(safeConstraintLinearSpeed(drive.getMaxLinearSpeedMps()), maxLinearSpeedCapMps);
    if (Double.compare(maxV, lastConstraintLinearMps) != 0) {
      TrapezoidProfile.Constraints linearConstraints =
          new TrapezoidProfile.Constraints(maxV, DEFAULT_MAX_LINEAR_ACCEL_MPS2);
      xController.setConstraints(linearConstraints);
      yController.setConstraints(linearConstraints);
      lastConstraintLinearMps = maxV;
    }
    double maxOmega =
        Math.min(
            safeConstraintAngularSpeed(drive.getMaxAngularSpeedRadPerSec()),
            maxAngularSpeedCapRadPerSec);
    if (Double.compare(maxOmega, lastConstraintAngularRadPerSec) != 0) {
      thetaController.setConstraints(
          new TrapezoidProfile.Constraints(maxOmega, DEFAULT_MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ));
      lastConstraintAngularRadPerSec = maxOmega;
    }
  }

  @Override
  public void initialize() {
    refreshConstraints();
    Pose2d current = drive.getPose();
    xController.reset(current.getX());
    yController.reset(current.getY());
    thetaController.reset(current.getRotation().getRadians());
  }

  @Override
  public void execute() {
    Pose2d current = drive.getPose();
    Pose2d target = targetPoseSupplier.get();

    double vx = xController.calculate(current.getX(), target.getX());
    double vy = yController.calculate(current.getY(), target.getY());
    double linearNorm = Math.hypot(vx, vy);
    if (Double.isFinite(maxLinearSpeedCapMps) && linearNorm > maxLinearSpeedCapMps) {
      double scale = maxLinearSpeedCapMps / linearNorm;
      vx *= scale;
      vy *= scale;
    }
    double omega =
        thetaController.calculate(
            current.getRotation().getRadians(), target.getRotation().getRadians());
    if (Double.isFinite(maxAngularSpeedCapRadPerSec)) {
      omega = Math.max(-maxAngularSpeedCapRadPerSec, Math.min(maxAngularSpeedCapRadPerSec, omega));
    }
    scratchFieldSpeeds.vxMetersPerSecond = vx;
    scratchFieldSpeeds.vyMetersPerSecond = vy;
    scratchFieldSpeeds.omegaRadiansPerSecond = omega;

    drive.runFieldRelative(
        scratchFieldSpeeds, deadManHeldSupplier.getAsBoolean(), drive.getLastVisionSightAgeSec());

    double posErrorM = current.getTranslation().getDistance(target.getTranslation());
    double angleErrorDeg = Math.abs(current.getRotation().minus(target.getRotation()).getDegrees());

    Logger.recordOutput("DriveToPose/TargetPose", target);
    Logger.recordOutput("DriveToPose/PositionErrorMeters", posErrorM);
    Logger.recordOutput("DriveToPose/AngleErrorDeg", angleErrorDeg);
    Logger.recordOutput("DriveToPose/AtGoal", atGoal());
  }

  public boolean atGoal() {
    Pose2d current = drive.getPose();
    Pose2d target = targetPoseSupplier.get();
    double posErr = current.getTranslation().getDistance(target.getTranslation());
    double angErrRad = Math.abs(current.getRotation().minus(target.getRotation()).getRadians());
    return posErr <= DEFAULT_POS_TOLERANCE_METERS && angErrRad <= DEFAULT_ANGLE_TOLERANCE_RAD;
  }

  @Override
  public boolean isFinished() {
    return atGoal();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stopOutputs();
  }
}
