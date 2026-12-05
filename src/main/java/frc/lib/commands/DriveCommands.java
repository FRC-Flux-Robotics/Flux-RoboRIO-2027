package frc.lib.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.drive.Drive;
import frc.lib.drive.SwerveConfig.CornerConfig;
import frc.lib.util.PiecewiseSensitivity;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Shared robot-agnostic swerve drive command factories: field-relative joystick drive with {@link
 * PiecewiseSensitivity} and bounded-arena geofence protection, heading-locked drive with live
 * constraint refresh, and gyro-guarded wheel radius characterization.
 */
public final class DriveCommands {
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KD = 0.25;
  private static final double ANGLE_MAX_ACCEL_RAD_PER_SEC_SQ = 20.0;

  private DriveCommands() {}

  /** Applies the 2D radial piecewise joystick transfer curve while preserving direction. */
  public static Translation2d getLinearVelocityFromJoysticks(
      double xInput, double yInput, PiecewiseSensitivity curve) {
    if (!Double.isFinite(xInput) || !Double.isFinite(yInput)) {
      return Translation2d.kZero;
    }
    double rawMag = Math.hypot(xInput, yInput);
    if (rawMag < 1e-6) {
      return Translation2d.kZero;
    }
    double curvedMag = Math.abs(curve.transfer(Math.min(1.0, rawMag)));
    double invMag = 1.0 / rawMag;
    return new Translation2d(curvedMag * (xInput * invMag), curvedMag * (yInput * invMag));
  }

  /**
   * Field-relative joystick drive command using a shared {@link PiecewiseSensitivity} curve,
   * alliance-aware operator forward, and automatic bounded-arena geofence braking.
   */
  public static Command joystickDrive(
      Drive drive,
      PiecewiseSensitivity sensitivity,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier deadManHeldSupplier) {
    return joystickDrive(
        drive, sensitivity, sensitivity, xSupplier, ySupplier, omegaSupplier, deadManHeldSupplier);
  }

  /**
   * Field-relative joystick drive command using separate translation and rotation {@link
   * PiecewiseSensitivity} curves, alliance-aware operator forward, and automatic geofence braking.
   */
  public static Command joystickDrive(
      Drive drive,
      PiecewiseSensitivity linearSensitivity,
      PiecewiseSensitivity rotSensitivity,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier deadManHeldSupplier) {
    final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();
    return Commands.run(
            () -> {
              if (!DriverStation.isTeleopEnabled()) {
                drive.stopOutputs();
                return;
              }
              Translation2d linearPct =
                  getLinearVelocityFromJoysticks(
                      xSupplier.getAsDouble(), ySupplier.getAsDouble(), linearSensitivity);
              double omegaPct = rotSensitivity.transfer(omegaSupplier.getAsDouble());

              Translation2d fieldLinearPct =
                  linearPct.rotateBy(drive.getFieldFrame().operatorForward());
              double maxLinear = drive.getMaxLinearSpeedMps();
              double maxAngular = drive.getMaxAngularSpeedRadPerSec();

              scratchFieldSpeeds.vxMetersPerSecond = fieldLinearPct.getX() * maxLinear;
              scratchFieldSpeeds.vyMetersPerSecond = fieldLinearPct.getY() * maxLinear;
              scratchFieldSpeeds.omegaRadiansPerSecond = omegaPct * maxAngular;
              drive.runFieldRelative(
                  scratchFieldSpeeds,
                  deadManHeldSupplier.getAsBoolean(),
                  drive.getLastVisionSightAgeSec());
            },
            drive)
        .finallyDo(drive::stopOutputs);
  }

  /**
   * Field-relative joystick translation paired with closed-loop heading lock to a target {@link
   * Rotation2d} supplier (e.g., Hub target, Coral station, or cardinal snap).
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      PiecewiseSensitivity sensitivity,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> targetHeadingSupplier,
      BooleanSupplier deadManHeldSupplier) {
    return joystickDriveAtAngle(
        drive,
        sensitivity,
        xSupplier,
        ySupplier,
        targetHeadingSupplier,
        () -> 0.0,
        deadManHeldSupplier);
  }

  private static double safeMaxAngularSpeed(double rawAngularSpeedRadPerSec) {
    return (Double.isFinite(rawAngularSpeedRadPerSec) && rawAngularSpeedRadPerSec > 0.0)
        ? Math.max(Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC, rawAngularSpeedRadPerSec)
        : Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC;
  }

  /**
   * Field-relative joystick translation paired with closed-loop heading lock and angular velocity
   * feedforward ({@code headingFeedforwardRadPerSecSupplier}) to eliminate dynamic lead lag during
   * Shoot-on-the-Move, refreshing {@link TrapezoidProfile.Constraints} in {@code initialize()}.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      PiecewiseSensitivity sensitivity,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> targetHeadingSupplier,
      DoubleSupplier headingFeedforwardRadPerSecSupplier,
      BooleanSupplier deadManHeldSupplier,
      Subsystem... extraRequirements) {
    double initialMaxAngular = safeMaxAngularSpeed(drive.getMaxAngularSpeedRadPerSec());
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(initialMaxAngular, ANGLE_MAX_ACCEL_RAD_PER_SEC_SQ));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    final double[] lastConstraintAngular = {initialMaxAngular};
    final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();

    Subsystem[] allRequirements = new Subsystem[1 + extraRequirements.length];
    allRequirements[0] = drive;
    System.arraycopy(extraRequirements, 0, allRequirements, 1, extraRequirements.length);

    return Commands.run(
            () -> {
              Translation2d linearPct =
                  getLinearVelocityFromJoysticks(
                      xSupplier.getAsDouble(), ySupplier.getAsDouble(), sensitivity);
              Translation2d fieldLinearPct =
                  linearPct.rotateBy(drive.getFieldFrame().operatorForward());
              double maxLinear = drive.getMaxLinearSpeedMps();
              double maxAngular = safeMaxAngularSpeed(drive.getMaxAngularSpeedRadPerSec());

              Rotation2d currentHeading = drive.getPose().getRotation();
              Rotation2d targetHeading = targetHeadingSupplier.get();
              double rawOmegaCmd =
                  angleController.calculate(currentHeading.getRadians(), targetHeading.getRadians())
                      + headingFeedforwardRadPerSecSupplier.getAsDouble();
              double omegaCmd = MathUtil.clamp(rawOmegaCmd, -maxAngular, maxAngular);

              scratchFieldSpeeds.vxMetersPerSecond = fieldLinearPct.getX() * maxLinear;
              scratchFieldSpeeds.vyMetersPerSecond = fieldLinearPct.getY() * maxLinear;
              scratchFieldSpeeds.omegaRadiansPerSecond = omegaCmd;
              drive.runFieldRelative(
                  scratchFieldSpeeds,
                  deadManHeldSupplier.getAsBoolean(),
                  drive.getLastVisionSightAgeSec());
            },
            allRequirements)
        .beforeStarting(() -> {
          double liveMaxAngular = safeMaxAngularSpeed(drive.getMaxAngularSpeedRadPerSec());
          if (Double.compare(liveMaxAngular, lastConstraintAngular[0]) != 0) {
            angleController.setConstraints(
                new TrapezoidProfile.Constraints(liveMaxAngular, ANGLE_MAX_ACCEL_RAD_PER_SEC_SQ));
            lastConstraintAngular[0] = liveMaxAngular;
          }
          angleController.reset(drive.getPose().getRotation().getRadians());
        })
        .finallyDo(drive::stopOutputs);
  }

  /**
   * Automated spin-in-place wheel-radius characterization command: aligns modules, rotates slowly
   * in place, integrates unwrapped gyro yaw delta against mean wheel angular displacement across
   * all 4 swerve corners, and logs {@code Drive/WheelRadiusCharacterizationMeters}. Aborts with
   * {@link DriverStation#reportError} without publishing a radius if the gyro disconnects.
   */
  public static Command wheelRadiusCharacterization(Drive drive) {
    final double omegaTargetRadPerSec = 1.0;
    final double alignDwellSec = 0.50;
    final double[] elapsedSec = new double[1];
    final boolean[] baselineCaptured = new boolean[1];
    final boolean[] aborted = new boolean[1];
    final double[] startGyroYawRad = new double[1];
    final double[][] startWheelPosRad = new double[1][];
    final ChassisSpeeds scratchSpinSpeeds = new ChassisSpeeds();

    double sumRadius = 0.0;
    CornerConfig[] corners = drive.getConfig().corners();
    for (CornerConfig corner : corners) {
      sumRadius += corner.moduleTranslation().getNorm();
    }
    final double driveBaseRadiusMeters =
        (corners.length > 0 && sumRadius > 1e-6) ? (sumRadius / corners.length) : 0.40;

    return Commands.run(
            () -> {
              if (aborted[0]) {
                drive.stopOutputs();
                return;
              }
              double dt = drive.getLoopPeriodSeconds();
              elapsedSec[0] += dt;
              if (elapsedSec[0] < alignDwellSec) {
                scratchSpinSpeeds.vxMetersPerSecond = 0.0;
                scratchSpinSpeeds.vyMetersPerSecond = 0.0;
                scratchSpinSpeeds.omegaRadiansPerSecond = 0.05;
                drive.runVelocity(scratchSpinSpeeds);
                return;
              }
              if (!drive.isGyroConnected()) {
                aborted[0] = true;
                drive.stopOutputs();
                DriverStation.reportError(
                    "WheelRadiusCharacterization aborted: gyro disconnected (refusing to publish"
                        + " wheel radius).",
                    false);
                return;
              }
              if (!baselineCaptured[0]) {
                startGyroYawRad[0] = drive.getUnwrappedGyroYawRad();
                startWheelPosRad[0] = drive.getWheelRadiusCharacterizationPositionsRad();
                baselineCaptured[0] = true;
              }
              double ramp = Math.min(1.0, (elapsedSec[0] - alignDwellSec) / 0.50);
              scratchSpinSpeeds.vxMetersPerSecond = 0.0;
              scratchSpinSpeeds.vyMetersPerSecond = 0.0;
              scratchSpinSpeeds.omegaRadiansPerSecond = omegaTargetRadPerSec * ramp;
              drive.runVelocity(scratchSpinSpeeds);

              double gyroDeltaRad = Math.abs(drive.getUnwrappedGyroYawRad() - startGyroYawRad[0]);
              double[] currentWheelPosRad = drive.getWheelRadiusCharacterizationPositionsRad();
              double wheelDeltaSum = 0.0;
              int n = Math.min(currentWheelPosRad.length, startWheelPosRad[0].length);
              for (int i = 0; i < n; i++) {
                wheelDeltaSum += Math.abs(currentWheelPosRad[i] - startWheelPosRad[0][i]);
              }
              double avgWheelDeltaRad = (n > 0) ? (wheelDeltaSum / n) : 0.0;
              Logger.recordOutput("Drive/WheelRadiusGyroDeltaRad", gyroDeltaRad);
              Logger.recordOutput("Drive/WheelRadiusAvgWheelDeltaRad", avgWheelDeltaRad);

              if (gyroDeltaRad > 0.50 && avgWheelDeltaRad > 0.50) {
                double estimatedRadius = (gyroDeltaRad * driveBaseRadiusMeters) / avgWheelDeltaRad;
                Logger.recordOutput("Drive/WheelRadiusCharacterizationMeters", estimatedRadius);
              }
            },
            drive)
        .beforeStarting(() -> {
          elapsedSec[0] = 0.0;
          baselineCaptured[0] = false;
          aborted[0] = false;
          startGyroYawRad[0] = drive.getUnwrappedGyroYawRad();
          startWheelPosRad[0] = drive.getWheelRadiusCharacterizationPositionsRad();
        })
        .until(() -> aborted[0])
        .finallyDo(drive::stopOutputs);
  }

  /** Creates a WPILib {@link SysIdRoutine} for linear swerve translation (4 V dynamic cap). */
  public static SysIdRoutine createTranslationSysIdRoutine(Drive drive) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(
            Units.Volts.of(1.0).per(Units.Second),
            Units.Volts.of(4.0),
            Units.Seconds.of(6.0),
            state -> Logger.recordOutput("Drive/SysIdTranslationState", state.toString())),
        new SysIdRoutine.Mechanism(
            (Voltage volts) -> drive.runDriveCharacterization(volts.in(Units.Volts)), null, drive));
  }

  /** Creates a WPILib {@link SysIdRoutine} for swerve steer azimuth characterization (6 V cap). */
  public static SysIdRoutine createSteerSysIdRoutine(Drive drive) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(
            Units.Volts.of(1.0).per(Units.Second),
            Units.Volts.of(6.0),
            Units.Seconds.of(6.0),
            state -> Logger.recordOutput("Drive/SysIdSteerState", state.toString())),
        new SysIdRoutine.Mechanism(
            (Voltage volts) -> drive.runSteerCharacterization(volts.in(Units.Volts)), null, drive));
  }

  /**
   * Creates a WPILib {@link SysIdRoutine} for in-place swerve rotation characterization (4 V cap).
   */
  public static SysIdRoutine createRotationSysIdRoutine(Drive drive) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(
            Units.Volts.of(1.0).per(Units.Second),
            Units.Volts.of(4.0),
            Units.Seconds.of(6.0),
            state -> Logger.recordOutput("Drive/SysIdRotationState", state.toString())),
        new SysIdRoutine.Mechanism(
            (Voltage volts) -> drive.runRotationCharacterization(volts.in(Units.Volts)),
            null,
            drive));
  }

  public static Command sysIdTranslationQuasistatic(Drive drive, SysIdRoutine.Direction direction) {
    return createTranslationSysIdRoutine(drive)
        .quasistatic(direction)
        .finallyDo(drive::stopOutputs);
  }

  public static Command sysIdTranslationDynamic(Drive drive, SysIdRoutine.Direction direction) {
    return createTranslationSysIdRoutine(drive).dynamic(direction).finallyDo(drive::stopOutputs);
  }

  public static Command sysIdSteerQuasistatic(Drive drive, SysIdRoutine.Direction direction) {
    return createSteerSysIdRoutine(drive).quasistatic(direction).finallyDo(drive::stopOutputs);
  }

  public static Command sysIdSteerDynamic(Drive drive, SysIdRoutine.Direction direction) {
    return createSteerSysIdRoutine(drive).dynamic(direction).finallyDo(drive::stopOutputs);
  }

  public static Command sysIdRotationQuasistatic(Drive drive, SysIdRoutine.Direction direction) {
    return createRotationSysIdRoutine(drive).quasistatic(direction).finallyDo(drive::stopOutputs);
  }

  public static Command sysIdRotationDynamic(Drive drive, SysIdRoutine.Direction direction) {
    return createRotationSysIdRoutine(drive).dynamic(direction).finallyDo(drive::stopOutputs);
  }
}
