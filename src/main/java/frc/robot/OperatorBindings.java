package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.commands.DriveCommands;
import frc.lib.commands.DriveToPose;
import frc.lib.commands.HardStopHomingCmd;
import frc.lib.commands.PitSystemCheckCmd;
import frc.lib.commands.PitSystemCheckCmd.PositionCheckTarget;
import frc.lib.commands.PitSystemCheckCmd.VelocityCheckTarget;
import frc.lib.drive.Drive;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.util.FieldPositions;
import frc.lib.util.PiecewiseSensitivity;
import frc.robot.RobotIoFactory.WiredHardware;
import frc.robot.Superstructure.State;
import frc.robot.commands.ShotCalibrationCmd;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

/**
 * Configures Driver (Port 0) and Operator (Port 1) Xbox bindings with strict {@link
 * RobotModeTriggers#teleop()}, {@code DriverStation.isDisabled() ||
 * DriverStation.isTeleopEnabled()} reset gating, VirtualGeofence dead-man wiring, collision-free
 * Intake/Outtake bumper handoff, and superstructure-guarded encoder reset and homing triggers.
 */
public final class OperatorBindings {

  private OperatorBindings() {}

  public static void configure(
      RobotContainer container,
      CommandXboxController driverController,
      CommandXboxController operatorController,
      WiredHardware hardware) {
    Drive drive = hardware.drive();
    Superstructure superstructure = hardware.superstructure();
    PositionMechanism tilter = hardware.tilter();
    PositionMechanism hood = hardware.hood();
    PiecewiseSensitivity joystickSensitivity = hardware.joystickSensitivity();
    PiecewiseSensitivity rotationSensitivity = hardware.rotationSensitivity();
    Trigger teleop = RobotModeTriggers.teleop();
    Trigger disabledOrTeleopEnabled =
        new Trigger(() -> DriverStation.isDisabled() || DriverStation.isTeleopEnabled());

    drive.setVirtualGeofenceDeadMan(() ->
        (DriverStation.isAutonomousEnabled() && !DriverStation.isFMSAttached())
            || (DriverStation.isTeleopEnabled() && driverController.getLeftTriggerAxis() > 0.5));

    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            joystickSensitivity,
            rotationSensitivity,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX(),
            () -> driverController.getLeftTriggerAxis() > 0.5));

    if (!container.isGhostSuperstructureActive()) {
      ShotSolution[] latestSolution = {
        new ShotSolution(drive.getRotation(), 0.0, 0.0, 0.0, 0.0, 0.0)
      };
      teleop
          .and(driverController.rightTrigger())
          .whileTrue(
              DriveCommands.joystickDriveAtAngle(
                      drive,
                      joystickSensitivity,
                      () -> -driverController.getLeftY(),
                      () -> -driverController.getLeftX(),
                      () -> {
                        latestSolution[0] = container.updateShootOnTheMove(true);
                        return latestSolution[0].driveAimHeading();
                      },
                      () -> latestSolution[0].headingFeedforwardRadPerSec(),
                      () -> driverController.getLeftTriggerAxis() > 0.5,
                      superstructure)
                  .finallyDo(() -> superstructure.requestState(State.IDLE)))
          .onFalse(
              Commands.runOnce(() -> superstructure.requestState(State.IDLE), superstructure)
                  .ignoringDisable(true));
    }

    if (hardware.cameraCount() > 0) {
      teleop
          .and(driverController.a())
          .whileTrue(
              Commands.defer(
                  () -> {
                    Pose2d targetPose =
                        RobotContainer.getHubAlignTargetPose(FieldPositions.isRedAlliance());
                    return new DriveToPose(
                        drive, () -> targetPose, () -> driverController.getLeftTriggerAxis() > 0.5);
                  },
                  Set.of(drive)));
    }
    teleop
        .and(driverController.b())
        .whileTrue(Commands.run(drive::stopWithX, drive).finallyDo(drive::stopOutputs));
    disabledOrTeleopEnabled
        .and(driverController.y())
        .onTrue(Commands.runOnce(container::resetFieldHeading).ignoringDisable(true));
    if (hardware.cameraCount() > 0) {
      RobotModeTriggers.disabled()
          .and(driverController.back())
          .onTrue(
              Commands.runOnce(() ->
                      hardware
                          .preMatchCalibrator()
                          .rearmVisionCalibration(DriverStation.isDisabled()))
                  .ignoringDisable(true));
    }
    bindPitButton(driverController.start(), container.createPitSystemCheckCommand());

    if (!container.isGhostSuperstructureActive()) {
      teleop
          .and(operatorController.leftBumper())
          .onTrue(
              Commands.runOnce(() -> superstructure.requestState(State.INTAKING), superstructure))
          .onFalse(
              Commands.runOnce(
                      () -> handleIntakeBumperRelease(superstructure, operatorController),
                      superstructure)
                  .ignoringDisable(true));
      teleop
          .and(operatorController.rightBumper())
          .onTrue(
              Commands.runOnce(() -> superstructure.requestState(State.OUTTAKING), superstructure))
          .onFalse(
              Commands.runOnce(
                      () -> handleOuttakeBumperRelease(superstructure, operatorController),
                      superstructure)
                  .ignoringDisable(true));
      teleop
          .and(operatorController.rightTrigger())
          .whileTrue(container.createManualShortShotCommand())
          .onFalse(
              Commands.runOnce(() -> superstructure.requestState(State.IDLE), superstructure)
                  .ignoringDisable(true));
      bindPitButton(operatorController.y(), container.createShotCalibrationCommand());
      bindPitButton(operatorController.start(), container.createSafeHoodHomingCommand());
      disabledOrTeleopEnabled
          .and(operatorController.back())
          .onTrue(
              Commands.runOnce(
                      container::resetMechanismEncodersIfIdleAndStowed,
                      superstructure,
                      tilter,
                      hood)
                  .ignoringDisable(true));

      teleop
          .and(operatorController.povUp())
          .whileTrue(container.createManualJogCommand(hood, RobotContainer.MANUAL_JOG_VOLTS));
      teleop
          .and(operatorController.povDown())
          .whileTrue(container.createManualJogCommand(hood, -RobotContainer.MANUAL_JOG_VOLTS));
      teleop
          .and(operatorController.povLeft())
          .whileTrue(container.createManualJogCommand(tilter, -RobotContainer.MANUAL_JOG_VOLTS));
      teleop
          .and(operatorController.povRight())
          .whileTrue(container.createManualJogCommand(tilter, RobotContainer.MANUAL_JOG_VOLTS));
    }
  }

  private static void bindPitButton(Trigger button, Command command) {
    // Only a button edge can start a test. Losing field control with Start held is not an edge.
    Command guarded = guardPitCommand(command);
    button.onTrue(
        Commands.runOnce(() -> {
          if (RobotContainer.isPitTestAllowed()) {
            CommandScheduler.getInstance().schedule(guarded);
          }
        }));
  }

  static Command guardPitCommand(Command command) {
    // A race with a wait condition would still execute the motor command on the forbidden tick.
    return new WrapperCommand(command) {
      private boolean started;
      private boolean blocked;

      @Override
      public void initialize() {
        blocked = !RobotContainer.isPitTestAllowed() || !DriverStation.isEnabled();
        started = !blocked;
        if (started) {
          super.initialize();
        }
      }

      @Override
      public void execute() {
        blocked |= !RobotContainer.isPitTestAllowed() || !DriverStation.isEnabled();
        if (!blocked) {
          super.execute();
        }
      }

      @Override
      public boolean isFinished() {
        return blocked || super.isFinished();
      }

      @Override
      public void end(boolean interrupted) {
        if (started) {
          super.end(interrupted || blocked);
          started = false;
        }
      }
    };
  }

  /**
   * Prevents releasing {@code LB} from cancelling an active {@code RB} {@link State#OUTTAKING}
   * command, while smoothly returning to {@link State#OUTTAKING} if {@code RB} is still held.
   */
  static void handleIntakeBumperRelease(
      Superstructure superstructure, CommandXboxController operatorController) {
    if (superstructure.getState() != State.INTAKING) {
      return;
    }
    if (DriverStation.isTeleopEnabled() && operatorController.rightBumper().getAsBoolean()) {
      superstructure.requestState(State.OUTTAKING);
    } else {
      superstructure.requestState(State.IDLE);
    }
  }

  /**
   * Prevents releasing {@code RB} from cancelling an active {@code LB} {@link State#INTAKING}
   * command, while smoothly returning to {@link State#INTAKING} if {@code LB} is still held.
   */
  static void handleOuttakeBumperRelease(
      Superstructure superstructure, CommandXboxController operatorController) {
    if (superstructure.getState() != State.OUTTAKING) {
      return;
    }
    if (DriverStation.isTeleopEnabled() && operatorController.leftBumper().getAsBoolean()) {
      superstructure.requestState(State.INTAKING);
    } else {
      superstructure.requestState(State.IDLE);
    }
  }

  public static final double STOWED_RESET_TOLERANCE_ROT = 0.5;

  /**
   * Operator-guarded encoder zero: requires {@link State#IDLE} and stowed stops when already zeroed
   * while enabled so active mechanisms cannot be zeroed mid-travel.
   */
  public static boolean resetMechanismEncodersIfIdleAndStowed(
      WiredHardware hardware, Runnable resetAction) {
    if (hardware.superstructure().getState() != State.IDLE) {
      DriverStation.reportWarning(
          "Refusing encoder reset while Superstructure state="
              + hardware.superstructure().getState().name()
              + "; return to IDLE and stow first.",
          false);
      return false;
    }
    if (DriverStation.isEnabled()) {
      boolean tilterAway =
          hardware.tilter().isZeroConfirmed()
              && Math.abs(hardware.tilter().getPosition() - Superstructure.DEFAULT_TILTER_STOW_ROT)
                  > STOWED_RESET_TOLERANCE_ROT;
      boolean hoodAway =
          hardware.hood().isZeroConfirmed()
              && Math.abs(hardware.hood().getPosition()) > STOWED_RESET_TOLERANCE_ROT;
      if (tilterAway || hoodAway) {
        DriverStation.reportWarning(
            "Refusing encoder reset while Tilter/Hood are not at stowed stops.", false);
        return false;
      }
    }
    resetAction.run();
    return true;
  }

  public static Command createSafeHoodHomingCommand(
      WiredHardware hardware, Runnable resetToIdleAction) {
    return Commands.runOnce(resetToIdleAction, hardware.superstructure())
        .andThen(new HardStopHomingCmd(hardware.hood()));
  }

  public static Command createManualJogCommand(
      WiredHardware hardware,
      PositionMechanism mechanism,
      double volts,
      Runnable resetToIdleAction) {
    return Commands.run(() -> mechanism.jogVoltage(volts), mechanism, hardware.superstructure())
        .beforeStarting(resetToIdleAction)
        .finallyDo(mechanism::stop);
  }

  public static Command createManualShortShotCommand(WiredHardware hardware) {
    Superstructure ss = hardware.superstructure();
    return Commands.run(
            () -> {
              ShotSolution shortPreset = hardware.shotCalculator().getShortRangePreset();
              ss.shoot(
                  shortPreset.shooterRps(),
                  shortPreset.hoodRotations(),
                  0.0,
                  !hardware.shotCalculator().isEmpty());
            },
            ss)
        .finallyDo(() -> ss.requestState(State.IDLE));
  }

  public static PitSystemCheckCmd createPitSystemCheckCommand(
      WiredHardware hardware, boolean ghostMode, Runnable resetToIdleAction) {
    if (ghostMode) {
      return new PitSystemCheckCmd(hardware.drive(), List.of(), List.of(), resetToIdleAction);
    }
    return new PitSystemCheckCmd(
        hardware.drive(),
        List.of(
            new PositionCheckTarget(hardware.tilter(), -2.0, 0.0),
            new PositionCheckTarget(hardware.hood(), 2.0, 0.0)),
        List.of(
            new VelocityCheckTarget(hardware.intake(), 20.0),
            new VelocityCheckTarget(hardware.indexer(), 20.0),
            new VelocityCheckTarget(hardware.feeder(), -20.0),
            new VelocityCheckTarget(hardware.shooter(), 25.0)),
        resetToIdleAction,
        hardware.superstructure());
  }

  public static ShotCalibrationCmd createShotCalibrationCommand(WiredHardware hardware) {
    return new ShotCalibrationCmd(
        hardware.drive(),
        hardware.superstructure(),
        hardware.shotCalculator(),
        () -> FieldPositions.forAlliance(RobotContainer.HUB_TARGET_METERS));
  }

  public static ShotSolution updateShootOnTheMove(WiredHardware hardware, boolean fireWhenReady) {
    Drive drive = hardware.drive();
    Pose2d pose = drive.getPose();
    ChassisSpeeds fieldSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(drive.getChassisSpeeds(), pose.getRotation());
    ShotSolution solution =
        hardware
            .shotCalculator()
            .calculate(
                pose, fieldSpeeds, FieldPositions.forAlliance(RobotContainer.HUB_TARGET_METERS));
    double headingErrorRad =
        Math.abs(
            MathUtil.angleModulus(
                solution.driveAimHeading().minus(pose.getRotation()).getRadians()));
    boolean inRange = hardware.shotCalculator().isInRange(solution.effectiveDistanceMeters());
    hardware.superstructure().applyShotSolution(solution, fireWhenReady, headingErrorRad, inRange);
    return solution;
  }

  public static void warmupHardware(WiredHardware hardware) {
    hardware.drive().warmup();
    hardware
        .shotCalculator()
        .calculate(
            hardware.drive().getPose(),
            new ChassisSpeeds(),
            FieldPositions.forAlliance(RobotContainer.HUB_TARGET_METERS));
    hardware.intake().periodic();
    hardware.tilter().periodic();
    hardware.indexer().periodic();
    hardware.feeder().periodic();
    hardware.shooter().periodic();
    hardware.hood().periodic();
    hardware.superstructure().periodic();
    Logger.recordOutput(
        "Superstructure/MechanismPoses3d", new Pose3d[] {Pose3d.kZero, Pose3d.kZero});
  }
}
