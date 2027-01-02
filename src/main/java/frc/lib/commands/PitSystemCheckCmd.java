package frc.lib.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.drive.Drive;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.VelocityMechanism;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import org.littletonrobotics.junction.Logger;

/**
 * One-Button Pre-Flight Pit System Check ({@code PitSystemCheckCmd}).
 *
 * <p>Steps all 4 swerve corners and every registered {@link PositionMechanism} and {@link
 * VelocityMechanism} sequentially with real settling windows (duration scales automatically with
 * registered actuator count), asserting connection health, CANcoder magnet health, final-2-loop
 * dual-target steer convergence (within {@code 5 deg} of {@code +45 deg} and {@code -30 deg}),
 * non-zero motion/velocity in the commanded safe direction, and peak stator current {@code <= 60 A}
 * on every checked actuator.
 */
public class PitSystemCheckCmd extends Command {
  public static final int DEFAULT_STEP_LOOPS = 60; // 1.20 s active window per actuator at 50 Hz
  public static final int DEFAULT_SETTLE_LOOPS = 25; // 0.50 s settle/return window per actuator
  public static final double MAX_SAFE_STATOR_AMPS = 60.0;
  public static final double MIN_SWERVE_SPEED_MPS = 0.25;
  public static final double MIN_SETTLED_CMD_MPS = 0.50;
  public static final double MAX_SETTLED_STEER_ERROR_DEG = 10.0;
  public static final double MAX_SETTLED_STEER_VEL_RAD_PER_SEC = 4.0;
  public static final int MIN_CONSECUTIVE_DIRECTION_LOOPS = 3;
  public static final double MIN_POSITION_DELTA_ROT = 0.15;
  public static final double MIN_POSITION_VELOCITY_RPS = 0.25;
  public static final Rotation2d STEER_TARGET_1 = Rotation2d.fromDegrees(45.0);
  public static final Rotation2d STEER_TARGET_2 = Rotation2d.fromDegrees(-30.0);
  public static final double MAX_STEER_ERROR_DEG = 5.0;

  private static final String[] CORNER_NAMES = {"DriveFL", "DriveFR", "DriveBL", "DriveBR"};

  /** Safe position target and return setpoint for sequential pit testing. */
  public record PositionCheckTarget(
      PositionMechanism mechanism, double activePosRot, double returnPosRot) {}

  /** Safe velocity target (signed RPS) for sequential pit testing. */
  public record VelocityCheckTarget(VelocityMechanism mechanism, double targetRps) {}

  private final Drive drive;
  private final List<PositionCheckTarget> positionTargets;
  private final List<VelocityCheckTarget> velocityTargets;
  private final int activeStepLoops;
  private final int settleLoops;
  private final int loopsPerStep;
  private final int totalSteps;
  private final int totalLoops;
  private final Runnable preCheckHook;

  private final List<String> failedActuators = new ArrayList<>();
  private int loopCount = 0;
  private int completedSteps = 0;
  private boolean passed = false;
  private String summary = "NOT_RUN";
  private String activeCornerLabel = null;
  private double lastLoggedCommandedSpeedMps = 0.0;

  private boolean stepConnected = false;
  private boolean stepEverDisconnected = false;
  private boolean stepNotZeroed = false;
  private boolean stepMagnetUnhealthy = false;
  private boolean stepTarget1PenultimateOk = false;
  private boolean stepTarget1FinalOk = false;
  private boolean stepTarget2PenultimateOk = false;
  private boolean stepTarget2FinalOk = false;
  private double stepTarget1PenultimateErrDeg = 180.0;
  private double stepTarget1FinalErrDeg = 180.0;
  private double stepTarget2PenultimateErrDeg = 180.0;
  private double stepTarget2FinalErrDeg = 180.0;
  private double stepMinSteerErr1Deg = 180.0;
  private double stepMinSteerErr2Deg = 180.0;
  private double stepPeakSpeed = 0.0;
  private double stepReverseSpeed = 0.0;
  private double stepPrevCmdSpeedMps = 0.0;
  private Rotation2d stepPrevSteerTarget = null;
  private int stepPrevTargetIndex = 0;
  private int stepLastEvalTargetIndex = 0;
  private int stepSettledSamples = 0;
  private int stepConsecutiveForwardLoops = 0;
  private int stepConsecutiveReverseLoops = 0;
  private int stepMaxConsecutiveForwardTarget1 = 0;
  private int stepMaxConsecutiveForwardTarget2 = 0;
  private int stepMaxConsecutiveReverseLoops = 0;
  private double stepPeakStatorAmps = 0.0;
  private double stepStartPosRot = 0.0;
  private double stepMaxDisplacementRot = 0.0;
  private double stepReverseDisplacementRot = 0.0;
  private double stepPeakVelRps = 0.0;
  private double stepReverseVelRps = 0.0;

  public PitSystemCheckCmd(
      Drive drive,
      List<PositionMechanism> positionMechanisms,
      List<VelocityMechanism> velocityMechanisms) {
    this(
        drive,
        buildDefaultPositionTargets(positionMechanisms),
        buildDefaultVelocityTargets(velocityMechanisms),
        DEFAULT_STEP_LOOPS,
        DEFAULT_SETTLE_LOOPS,
        () -> {});
  }

  public PitSystemCheckCmd(
      Drive drive,
      List<PositionCheckTarget> positionTargets,
      List<VelocityCheckTarget> velocityTargets,
      Runnable preCheckHook,
      Subsystem... extraRequirements) {
    this(
        drive,
        positionTargets,
        velocityTargets,
        DEFAULT_STEP_LOOPS,
        DEFAULT_SETTLE_LOOPS,
        preCheckHook,
        extraRequirements);
  }

  public PitSystemCheckCmd(
      Drive drive,
      List<PositionCheckTarget> positionTargets,
      List<VelocityCheckTarget> velocityTargets,
      int activeStepLoops,
      int settleLoops,
      Runnable preCheckHook,
      Subsystem... extraRequirements) {
    this.drive = drive;
    this.positionTargets = List.copyOf(positionTargets);
    this.velocityTargets = List.copyOf(velocityTargets);
    this.activeStepLoops = Math.max(4, activeStepLoops);
    this.settleLoops = Math.max(2, settleLoops);
    this.loopsPerStep = this.activeStepLoops + this.settleLoops;
    this.totalSteps =
        drive.getModuleCount() + this.positionTargets.size() + this.velocityTargets.size();
    this.totalLoops = this.totalSteps * this.loopsPerStep;
    this.preCheckHook = (preCheckHook != null) ? preCheckHook : () -> {};

    addRequirements(drive);
    for (PositionCheckTarget pt : this.positionTargets) {
      addRequirements(pt.mechanism());
    }
    for (VelocityCheckTarget vt : this.velocityTargets) {
      addRequirements(vt.mechanism());
    }
    if (extraRequirements != null) {
      for (Subsystem sub : extraRequirements) {
        if (sub != null) {
          addRequirements(sub);
        }
      }
    }
  }

  private static List<PositionCheckTarget> buildDefaultPositionTargets(
      List<PositionMechanism> mechanisms) {
    List<PositionCheckTarget> out = new ArrayList<>(mechanisms.size());
    for (PositionMechanism pm : mechanisms) {
      MechanismSpec spec = pm.getSpec();
      double activeTarget;
      double returnTarget = 0.0;
      if (spec.maxPosRot() <= 0.0 && spec.minPosRot() < 0.0) {
        activeTarget = Math.max(spec.minPosRot(), -2.0);
        returnTarget = Math.min(spec.maxPosRot(), 0.0);
      } else {
        activeTarget = Math.min(spec.maxPosRot(), Math.max(spec.minPosRot(), 2.0));
        returnTarget = Math.max(spec.minPosRot(), Math.min(spec.maxPosRot(), 0.0));
      }
      out.add(new PositionCheckTarget(pm, activeTarget, returnTarget));
    }
    return out;
  }

  private static List<VelocityCheckTarget> buildDefaultVelocityTargets(
      List<VelocityMechanism> mechanisms) {
    List<VelocityCheckTarget> out = new ArrayList<>(mechanisms.size());
    for (VelocityMechanism vm : mechanisms) {
      String lower = vm.getSpec().mechanism().toLowerCase(Locale.ROOT);
      double targetRps = 20.0;
      if (lower.contains("feeder")) {
        targetRps = -20.0;
      } else if (lower.contains("shooter") || lower.contains("flywheel")) {
        targetRps = 25.0;
      }
      out.add(new VelocityCheckTarget(vm, targetRps));
    }
    return out;
  }

  @Override
  public void initialize() {
    loopCount = 0;
    completedSteps = 0;
    passed = false;
    failedActuators.clear();
    summary = "RUNNING";
    activeCornerLabel = null;
    lastLoggedCommandedSpeedMps = 0.0;
    preCheckHook.run();
    stopAllActuators();
    resetStepAccumulators();
    Logger.recordOutput("PitCheck/Passed", false);
    Logger.recordOutput("PitCheck/Summary", summary);
    Logger.recordOutput("PitCheck/ActiveStep", "STARTING");
    Logger.recordOutput("PitCheck/FailedActuators", "");
  }

  @Override
  public void execute() {
    if (loopCount >= totalLoops) {
      return;
    }
    int stepIdx = loopCount / loopsPerStep;
    int localLoop = (loopCount % loopsPerStep) + 1;
    loopCount++;

    if (localLoop == 1) {
      stopAllActuators();
      resetStepAccumulators();
    }

    int cornerCount = drive.getModuleCount();
    int posCount = positionTargets.size();
    boolean activePhase = localLoop <= activeStepLoops;
    boolean sampleConnection = localLoop >= 2;

    if (stepIdx < cornerCount) {
      String label = (stepIdx < CORNER_NAMES.length) ? CORNER_NAMES[stepIdx] : "Drive" + stepIdx;
      activeCornerLabel = label;
      Logger.recordOutput("PitCheck/ActiveStep", label);
      int target1Loops = Math.max(2, activeStepLoops / 2);
      Rotation2d actualAngle = drive.getModuleAngle(stepIdx);
      if (localLoop >= 2 && localLoop <= target1Loops + 1) {
        double err1Deg =
            actualAngle != null
                ? steerErrorDeg(actualAngle, STEER_TARGET_1)
                : Double.POSITIVE_INFINITY;
        stepMinSteerErr1Deg = Math.min(stepMinSteerErr1Deg, err1Deg);
        if (localLoop == target1Loops) {
          stepTarget1PenultimateErrDeg = err1Deg;
          stepTarget1PenultimateOk = err1Deg <= MAX_STEER_ERROR_DEG;
        } else if (localLoop == target1Loops + 1) {
          stepTarget1FinalErrDeg = err1Deg;
          stepTarget1FinalOk = err1Deg <= MAX_STEER_ERROR_DEG;
        }
      } else if (localLoop >= target1Loops + 2 && localLoop <= activeStepLoops + 1) {
        double err2Deg =
            actualAngle != null
                ? steerErrorDeg(actualAngle, STEER_TARGET_2)
                : Double.POSITIVE_INFINITY;
        stepMinSteerErr2Deg = Math.min(stepMinSteerErr2Deg, err2Deg);
        if (localLoop == activeStepLoops) {
          stepTarget2PenultimateErrDeg = err2Deg;
          stepTarget2PenultimateOk = err2Deg <= MAX_STEER_ERROR_DEG;
        } else if (localLoop == activeStepLoops + 1) {
          stepTarget2FinalErrDeg = err2Deg;
          stepTarget2FinalOk = err2Deg <= MAX_STEER_ERROR_DEG;
        }
      }
      // Evaluate direction against the previous cycle's post-optimize command only while steer is
      // settled so rapid bevel-coupled steer slews cannot false-fail healthy swerve modules.
      if (localLoop >= 2 && localLoop <= activeStepLoops + 1) {
        if (stepPrevTargetIndex != stepLastEvalTargetIndex) {
          stepConsecutiveForwardLoops = 0;
          stepConsecutiveReverseLoops = 0;
          stepLastEvalTargetIndex = stepPrevTargetIndex;
        }
        double actualVelMps = drive.getModuleVelocityMps(stepIdx);
        double actualTurnVelRadPerSec = drive.getModuleTurnVelocityRadPerSec(stepIdx);
        boolean moduleConnectedNow = drive.isModuleConnected(stepIdx);
        boolean validSettledSample =
            moduleConnectedNow
                && stepPrevSteerTarget != null
                && actualAngle != null
                && Double.isFinite(actualVelMps)
                && Double.isFinite(actualTurnVelRadPerSec)
                && Math.abs(stepPrevCmdSpeedMps) >= MIN_SETTLED_CMD_MPS
                && steerErrorDeg(actualAngle, stepPrevSteerTarget) <= MAX_SETTLED_STEER_ERROR_DEG
                && Math.abs(actualTurnVelRadPerSec) <= MAX_SETTLED_STEER_VEL_RAD_PER_SEC;
        if (validSettledSample) {
          stepSettledSamples++;
          double signedSpeed = actualVelMps * Math.signum(stepPrevCmdSpeedMps);
          stepPeakSpeed = Math.max(stepPeakSpeed, signedSpeed);
          stepReverseSpeed = Math.max(stepReverseSpeed, -signedSpeed);
          if (signedSpeed >= MIN_SWERVE_SPEED_MPS) {
            stepConsecutiveForwardLoops++;
            stepConsecutiveReverseLoops = 0;
            if (stepPrevTargetIndex == 1) {
              stepMaxConsecutiveForwardTarget1 =
                  Math.max(stepMaxConsecutiveForwardTarget1, stepConsecutiveForwardLoops);
            } else if (stepPrevTargetIndex == 2) {
              stepMaxConsecutiveForwardTarget2 =
                  Math.max(stepMaxConsecutiveForwardTarget2, stepConsecutiveForwardLoops);
            }
          } else if (signedSpeed <= -MIN_SWERVE_SPEED_MPS) {
            stepConsecutiveReverseLoops++;
            stepConsecutiveForwardLoops = 0;
            stepMaxConsecutiveReverseLoops =
                Math.max(stepMaxConsecutiveReverseLoops, stepConsecutiveReverseLoops);
          } else {
            stepConsecutiveForwardLoops = 0;
            stepConsecutiveReverseLoops = 0;
          }
        } else {
          stepConsecutiveForwardLoops = 0;
          stepConsecutiveReverseLoops = 0;
        }
      }
      int brakeRampLoops = Math.max(0, settleLoops / 2);
      if (activePhase) {
        Rotation2d steerTarget = (localLoop <= target1Loops) ? STEER_TARGET_1 : STEER_TARGET_2;
        SwerveModuleState cmd = new SwerveModuleState(1.2, steerTarget);
        drive.runModuleTest(stepIdx, cmd);
        stepPrevCmdSpeedMps = cmd.speedMetersPerSecond;
        stepPrevSteerTarget = steerTarget;
        stepPrevTargetIndex = (localLoop <= target1Loops) ? 1 : 2;
        recordCornerCommandedSpeed(label, stepPrevCmdSpeedMps);
      } else if (localLoop <= activeStepLoops + brakeRampLoops) {
        stepPrevCmdSpeedMps = 0.0;
        stepPrevSteerTarget = null;
        stepPrevTargetIndex = 0;
        // Decelerate under stator-limited closed-loop velocity before passive NeutralOut Brake so
        // spinning wheels do not trigger unregulated phase-short braking spikes.
        drive.runModuleTest(stepIdx, new SwerveModuleState(0.0, STEER_TARGET_2));
        recordCornerCommandedSpeed(label, 0.0);
      } else {
        stepPrevCmdSpeedMps = 0.0;
        stepPrevSteerTarget = null;
        stepPrevTargetIndex = 0;
        drive.stopOutputs();
        recordCornerCommandedSpeed(label, 0.0);
      }
      if (sampleConnection) {
        boolean connected = drive.isModuleConnected(stepIdx);
        stepConnected |= connected;
        if (!connected) {
          stepEverDisconnected = true;
        }
        if (!drive.isModuleTurnMagnetHealthy(stepIdx)) {
          stepMagnetUnhealthy = true;
        }
      }
      // Sample stator current across the 1-cycle-delayed feedback window of all active commands
      // (loops 2..activeStepLoops+1) so the final active command's feedback is checked while
      // passive braking currents (loop >= activeStepLoops+2) are excluded.
      if (localLoop >= 2 && localLoop <= activeStepLoops + 1) {
        double cornerStator =
            Math.max(
                Math.abs(drive.getModuleDriveStatorCurrentAmps(stepIdx)),
                Math.abs(drive.getModuleTurnStatorCurrentAmps(stepIdx)));
        stepPeakStatorAmps = Math.max(stepPeakStatorAmps, cornerStator);
      }

      if (localLoop == loopsPerStep) {
        drive.stopOutputs();
        activeCornerLabel = null;
        boolean steerOk =
            stepTarget1PenultimateOk
                && stepTarget1FinalOk
                && stepTarget2PenultimateOk
                && stepTarget2FinalOk;
        boolean magnetOk = !stepMagnetUnhealthy;
        double target1Final2ErrDeg = Math.max(stepTarget1PenultimateErrDeg, stepTarget1FinalErrDeg);
        double target2Final2ErrDeg = Math.max(stepTarget2PenultimateErrDeg, stepTarget2FinalErrDeg);
        Logger.recordOutput("PitCheck/Actuator/" + label + "/SteerOk", steerOk);
        Logger.recordOutput("PitCheck/Actuator/" + label + "/MagnetHealthy", magnetOk);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/SteerTarget1Final2ErrDeg", target1Final2ErrDeg);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/SteerTarget2Final2ErrDeg", target2Final2ErrDeg);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/SteerTarget1MinErrDeg", stepMinSteerErr1Deg);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/SteerTarget2MinErrDeg", stepMinSteerErr2Deg);
        Logger.recordOutput("PitCheck/Actuator/" + label + "/SettledSamples", stepSettledSamples);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/MaxConsecutiveForwardTarget1",
            stepMaxConsecutiveForwardTarget1);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/MaxConsecutiveForwardTarget2",
            stepMaxConsecutiveForwardTarget2);
        Logger.recordOutput(
            "PitCheck/Actuator/" + label + "/MaxConsecutiveReverseLoops",
            stepMaxConsecutiveReverseLoops);
        int requiredConsecutive =
            Math.min(MIN_CONSECUTIVE_DIRECTION_LOOPS, Math.max(2, target1Loops - 1));
        boolean settledForwardOk =
            stepMaxConsecutiveForwardTarget1 >= requiredConsecutive
                && stepMaxConsecutiveForwardTarget2 >= requiredConsecutive;
        boolean sustainedReverse = stepMaxConsecutiveReverseLoops >= requiredConsecutive;
        evaluateStep(
            label,
            stepConnected && !stepEverDisconnected,
            settledForwardOk,
            sustainedReverse,
            false,
            steerOk,
            magnetOk,
            stepPeakStatorAmps);
      }
    } else if (stepIdx < cornerCount + posCount) {
      PositionCheckTarget target = positionTargets.get(stepIdx - cornerCount);
      PositionMechanism pm = target.mechanism();
      String label = pm.getSpec().mechanism();
      Logger.recordOutput("PitCheck/ActiveStep", label);
      if (localLoop == 1) {
        stepStartPosRot = pm.getPosition();
      }
      double expectedDelta = target.activePosRot() - stepStartPosRot;
      double dirSign =
          (Math.abs(expectedDelta) > 1e-4)
              ? Math.signum(expectedDelta)
              : (Math.abs(target.activePosRot()) > 1e-4 ? Math.signum(target.activePosRot()) : 1.0);
      if (!pm.isZeroConfirmed()) {
        stepNotZeroed = true;
        pm.stop();
      } else if (activePhase) {
        pm.setPosition(target.activePosRot());
        double signedDisp = (pm.getPosition() - stepStartPosRot) * dirSign;
        double signedVel = pm.getVelocity() * dirSign;
        stepMaxDisplacementRot = Math.max(stepMaxDisplacementRot, signedDisp);
        stepReverseDisplacementRot = Math.max(stepReverseDisplacementRot, -signedDisp);
        stepPeakVelRps = Math.max(stepPeakVelRps, signedVel);
        stepReverseVelRps = Math.max(stepReverseVelRps, -signedVel);
      } else {
        pm.setPosition(target.returnPosRot());
      }
      if (sampleConnection) {
        boolean connected = pm.isConnected();
        stepConnected |= connected;
        if (!connected) {
          stepEverDisconnected = true;
        }
      }
      stepPeakStatorAmps = Math.max(stepPeakStatorAmps, pm.getMaxMotorStatorCurrentAmps());

      if (localLoop == loopsPerStep) {
        pm.stop();
        boolean moved =
            !stepNotZeroed
                && (stepMaxDisplacementRot >= MIN_POSITION_DELTA_ROT
                    || stepPeakVelRps >= MIN_POSITION_VELOCITY_RPS);
        // Require opposite-direction displacement past start so healthy closed-loop overshoot
        // damping back toward setpoint never falsely triggers inverted-direction.
        boolean inverted = !stepNotZeroed && stepReverseDisplacementRot >= MIN_POSITION_DELTA_ROT;
        evaluateStep(
            label,
            stepConnected && !stepEverDisconnected,
            moved,
            inverted,
            stepNotZeroed,
            stepPeakStatorAmps);
      }
    } else {
      VelocityCheckTarget target = velocityTargets.get(stepIdx - cornerCount - posCount);
      VelocityMechanism vm = target.mechanism();
      String label = vm.getSpec().mechanism();
      Logger.recordOutput("PitCheck/ActiveStep", label);
      if (activePhase) {
        vm.setVelocity(target.targetRps());
        double signedVel = vm.getVelocity() * Math.signum(target.targetRps());
        stepPeakSpeed = Math.max(stepPeakSpeed, signedVel);
        stepReverseSpeed = Math.max(stepReverseSpeed, -signedVel);
      } else {
        vm.stop();
      }
      if (sampleConnection) {
        boolean connected = vm.isConnected();
        stepConnected |= connected;
        if (!connected) {
          stepEverDisconnected = true;
        }
      }
      if (localLoop >= 2 && localLoop <= activeStepLoops + 1) {
        stepPeakStatorAmps = Math.max(stepPeakStatorAmps, vm.getMaxMotorStatorCurrentAmps());
      }

      if (localLoop == loopsPerStep) {
        vm.stop();
        double minExpectedRps = Math.min(3.0, Math.abs(target.targetRps()) * 0.20);
        evaluateStep(
            label,
            stepConnected && !stepEverDisconnected,
            stepPeakSpeed >= minExpectedRps,
            stepReverseSpeed >= minExpectedRps,
            stepPeakStatorAmps);
      }
    }
  }

  /**
   * Computes steer alignment error in degrees modulo 180 deg so 180-deg optimized wheels aligned
   * along the target axis report 0 deg error while off-axis or frozen wheels fail.
   */
  public static double steerErrorDeg(Rotation2d actual, Rotation2d target) {
    double errDeg =
        Math.abs(MathUtil.inputModulus(actual.minus(target).getDegrees(), -180.0, 180.0));
    return Math.min(errDeg, Math.abs(180.0 - errDeg));
  }

  private void evaluateStep(
      String label,
      boolean connectedOk,
      boolean motionOk,
      boolean invertedMotion,
      double peakStatorAmps) {
    evaluateStep(label, connectedOk, motionOk, invertedMotion, false, true, true, peakStatorAmps);
  }

  private void evaluateStep(
      String label,
      boolean connectedOk,
      boolean motionOk,
      boolean invertedMotion,
      boolean notZeroed,
      double peakStatorAmps) {
    evaluateStep(
        label, connectedOk, motionOk, invertedMotion, notZeroed, true, true, peakStatorAmps);
  }

  private void evaluateStep(
      String label,
      boolean connectedOk,
      boolean motionOk,
      boolean invertedMotion,
      boolean notZeroed,
      boolean steerOk,
      boolean magnetOk,
      double peakStatorAmps) {
    completedSteps++;
    boolean currentOk = peakStatorAmps <= MAX_SAFE_STATOR_AMPS;
    boolean stepPassed =
        connectedOk
            && motionOk
            && currentOk
            && !invertedMotion
            && !notZeroed
            && steerOk
            && magnetOk;

    Logger.recordOutput("PitCheck/Actuator/" + label + "/Passed", stepPassed);
    Logger.recordOutput("PitCheck/Actuator/" + label + "/Connected", connectedOk);
    Logger.recordOutput("PitCheck/Actuator/" + label + "/PeakStatorAmps", peakStatorAmps);

    if (!stepPassed) {
      List<String> reasons = new ArrayList<>();
      if (!connectedOk) {
        reasons.add("disconnected");
      }
      if (!magnetOk) {
        reasons.add("bad-cancoder-magnet");
      }
      if (!steerOk) {
        double e1Final2 = Math.max(stepTarget1PenultimateErrDeg, stepTarget1FinalErrDeg);
        double e2Final2 = Math.max(stepTarget2PenultimateErrDeg, stepTarget2FinalErrDeg);
        reasons.add(
            String.format(Locale.US, "steer-tracking(e1=%.1fdeg,e2=%.1fdeg)", e1Final2, e2Final2));
      }
      if (notZeroed) {
        reasons.add("not-zeroed(press-Op-Back)");
      } else if (invertedMotion) {
        reasons.add("inverted-direction");
      } else if (!motionOk) {
        reasons.add("no-motion");
      }
      if (!currentOk) {
        reasons.add(String.format(Locale.US, "overcurrent=%.1fA", peakStatorAmps));
      }
      failedActuators.add(label + "[" + String.join(",", reasons) + "]");
    }
  }

  private void resetStepAccumulators() {
    stepConnected = false;
    stepEverDisconnected = false;
    stepNotZeroed = false;
    stepMagnetUnhealthy = false;
    stepTarget1PenultimateOk = false;
    stepTarget1FinalOk = false;
    stepTarget2PenultimateOk = false;
    stepTarget2FinalOk = false;
    stepTarget1PenultimateErrDeg = 180.0;
    stepTarget1FinalErrDeg = 180.0;
    stepTarget2PenultimateErrDeg = 180.0;
    stepTarget2FinalErrDeg = 180.0;
    stepMinSteerErr1Deg = 180.0;
    stepMinSteerErr2Deg = 180.0;
    stepPeakSpeed = 0.0;
    stepReverseSpeed = 0.0;
    stepPrevCmdSpeedMps = 0.0;
    stepPrevSteerTarget = null;
    stepPrevTargetIndex = 0;
    stepLastEvalTargetIndex = 0;
    stepSettledSamples = 0;
    stepConsecutiveForwardLoops = 0;
    stepConsecutiveReverseLoops = 0;
    stepMaxConsecutiveForwardTarget1 = 0;
    stepMaxConsecutiveForwardTarget2 = 0;
    stepMaxConsecutiveReverseLoops = 0;
    stepPeakStatorAmps = 0.0;
    stepStartPosRot = 0.0;
    stepMaxDisplacementRot = 0.0;
    stepReverseDisplacementRot = 0.0;
    stepPeakVelRps = 0.0;
    stepReverseVelRps = 0.0;
  }

  private void stopAllActuators() {
    drive.stopOutputs();
    for (PositionCheckTarget pt : positionTargets) {
      pt.mechanism().stop();
    }
    for (VelocityCheckTarget vt : velocityTargets) {
      vt.mechanism().stop();
    }
  }

  @Override
  public boolean isFinished() {
    return loopCount >= totalLoops;
  }

  @Override
  public void end(boolean interrupted) {
    stopAllActuators();
    if (activeCornerLabel != null) {
      recordCornerCommandedSpeed(activeCornerLabel, 0.0);
      activeCornerLabel = null;
    }
    passed = !interrupted && completedSteps == totalSteps && failedActuators.isEmpty();
    if (passed) {
      summary = "PASS (" + totalSteps + "/" + totalSteps + " actuators)";
    } else if (interrupted) {
      summary = "FAIL (Interrupted at step " + completedSteps + "/" + totalSteps + ")";
    } else {
      summary = "FAIL (" + String.join("; ", failedActuators) + ")";
    }
    boolean gyroConnected = drive.isGyroConnected();
    if (!gyroConnected) {
      DriverStation.reportWarning(
          "PitCheck: Gyro disconnected during pit check (heading/wheel-radius characterization"
              + " unavailable).",
          false);
    }
    Logger.recordOutput("PitCheck/Passed", passed);
    Logger.recordOutput("PitCheck/Summary", summary);
    Logger.recordOutput("PitCheck/ActiveStep", "DONE");
    Logger.recordOutput("PitCheck/FailedActuators", String.join("; ", failedActuators));
    Logger.recordOutput("PitCheck/GyroConnected", gyroConnected);
  }

  public boolean hasPassed() {
    return passed;
  }

  public String getSummary() {
    return summary;
  }

  public List<String> getFailedActuators() {
    return Collections.unmodifiableList(failedActuators);
  }

  private void recordCornerCommandedSpeed(String label, double speedMps) {
    lastLoggedCommandedSpeedMps = speedMps;
    Logger.recordOutput("PitCheck/Actuator/" + label + "/CommandedSpeedMps", speedMps);
  }

  public double getLastLoggedCommandedSpeedMps() {
    return lastLoggedCommandedSpeedMps;
  }

  public int getTotalLoops() {
    return totalLoops;
  }
}
