package frc.lib.mechanism;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.lib.drive.ModuleIOSim;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Physics simulation implementation of {@link MechanismIO} supporting {@link ElevatorSim} ({@code
 * ELEVATOR_STATIC}), {@link SingleJointedArmSim} ({@code ARM_COSINE}), and {@link DCMotorSim}
 * ({@code NONE}) with dual-motor {@code DCMotor.getKrakenX60Foc(2)} coupling when {@code
 * followerMotorId >= 0}, per-mechanism {@code moiKgM2}, flywheel shot-droop impulse injection, full
 * {@code kP/kI/kD/kS/kV/kA/kG} closed-loop control, and {@code VirtualBatterySim} terminal voltage
 * &amp; current-limit coupling.
 */
public class MechanismIOSim implements MechanismIO {
  public static final double ELEVATOR_METERS_PER_ROTATION = 0.030;
  public static final double DEFAULT_ARM_MOI_KGM2 = 0.065;
  public static final double DEFAULT_FLYWHEEL_MOI_KGM2 = 0.0045;
  public static final double DEFAULT_ROLLER_MOI_KGM2 = 0.0015;

  private static final double ELEVATOR_DRUM_RADIUS_M =
      ELEVATOR_METERS_PER_ROTATION / (2.0 * Math.PI);
  private static final double ELEVATOR_CARRIAGE_MASS_KG = 4.2;
  private static final double ARM_LENGTH_M = 0.45;
  private static final double MIN_RAIL_VOLTS = 4.5;
  private static final double NOMINAL_RAIL_VOLTS = 12.0;
  private static final double MAX_INTEGRAL_ERR = 50.0;

  public enum SimPlantType {
    DC_MOTOR,
    ELEVATOR_STATIC,
    ARM_COSINE
  }

  private final MechanismSpec spec;
  private final SimPlantType plantType;
  private final int motorCount;
  private final DCMotor motorModel;
  private final double effectiveGearing;
  private final double moiKgM2;
  private final DoubleSupplier batteryVoltageSupplier;
  private final DCMotorSim dcSim;
  private final ElevatorSim elevatorSim;
  private final SingleJointedArmSim armSim;
  private final double armRadPerPosRot;

  private double kP;
  private double kI;
  private double kD;
  private double kS;
  private double kV;
  private double kA;
  private double kG;

  private double loopPeriodSec = 0.020;
  private double appliedVolts = 0.0;
  private double targetPosRot = 0.0;
  private double targetVelRps = 0.0;
  private double prevTargetVelRps = 0.0;
  private double prevVelRps = 0.0;
  private double integralErr = 0.0;
  private double externalLoadTorqueNm = 0.0;
  private boolean closedLoopPos = false;
  private boolean closedLoopVel = false;

  public MechanismIOSim(MechanismSpec spec) {
    this(spec, () -> NOMINAL_RAIL_VOLTS);
  }

  public MechanismIOSim(MechanismSpec spec, DoubleSupplier batteryVoltageSupplier) {
    if (spec == null) {
      throw new IllegalArgumentException("MechanismIOSim spec must not be null");
    }
    this.spec = spec;
    this.batteryVoltageSupplier =
        (batteryVoltageSupplier != null) ? batteryVoltageSupplier : () -> NOMINAL_RAIL_VOLTS;
    this.kP = sanitizeNonNegative(spec.kP());
    this.kI = sanitizeNonNegative(spec.kI());
    this.kD = sanitizeNonNegative(spec.kD());
    this.kS = sanitizeNonNegative(spec.kS());
    this.kV = sanitizeNonNegative(spec.kV());
    this.kA = sanitizeNonNegative(spec.kA());
    this.kG = sanitizeNonNegative(spec.kG());

    this.motorCount = (spec.followerMotorId() >= 0) ? 2 : 1;
    DCMotor kraken = DCMotor.getKrakenX60Foc(this.motorCount);
    this.motorModel = kraken;
    double gearing =
        (Double.isFinite(spec.gearRatio()) && spec.gearRatio() > 0.0) ? spec.gearRatio() : 1.0;

    if ("ELEVATOR_STATIC".equalsIgnoreCase(spec.gravityType())) {
      this.plantType = SimPlantType.ELEVATOR_STATIC;
      this.effectiveGearing = gearing;
      this.moiKgM2 =
          (Double.isFinite(spec.moiKgM2()) && spec.moiKgM2() > 0.0)
              ? spec.moiKgM2()
              : ELEVATOR_CARRIAGE_MASS_KG * ELEVATOR_DRUM_RADIUS_M * ELEVATOR_DRUM_RADIUS_M;
      double minMeters = Math.max(0.0, spec.minPosRot() * ELEVATOR_METERS_PER_ROTATION);
      double maxMeters = Math.max(minMeters + 0.1, spec.maxPosRot() * ELEVATOR_METERS_PER_ROTATION);
      this.elevatorSim =
          new ElevatorSim(
              kraken,
              gearing,
              ELEVATOR_CARRIAGE_MASS_KG,
              ELEVATOR_DRUM_RADIUS_M,
              minMeters,
              maxMeters,
              true,
              minMeters);
      this.armSim = null;
      this.dcSim = null;
      this.armRadPerPosRot = 2.0 * Math.PI;
    } else if ("ARM_COSINE".equalsIgnoreCase(spec.gravityType())) {
      this.plantType = SimPlantType.ARM_COSINE;
      double armGearing = (gearing > 1.5) ? gearing : 40.0;
      this.effectiveGearing = armGearing;
      this.moiKgM2 =
          (Double.isFinite(spec.moiKgM2()) && spec.moiKgM2() > 0.0)
              ? spec.moiKgM2()
              : DEFAULT_ARM_MOI_KGM2;
      double spanRot = Math.abs(spec.maxPosRot() - spec.minPosRot());
      this.armRadPerPosRot = (spanRot > 2.0) ? (2.0 * Math.PI / armGearing) : (2.0 * Math.PI);
      double minRad = spec.minPosRot() * this.armRadPerPosRot;
      double maxRad = Math.max(minRad + 0.05, spec.maxPosRot() * this.armRadPerPosRot);
      double startRad = MathUtil.clamp(0.0, minRad, maxRad);
      this.armSim =
          new SingleJointedArmSim(
              kraken, armGearing, this.moiKgM2, ARM_LENGTH_M, minRad, maxRad, true, startRad);
      this.elevatorSim = null;
      this.dcSim = null;
    } else {
      this.plantType = SimPlantType.DC_MOTOR;
      this.effectiveGearing = gearing;
      this.moiKgM2 = resolveDefaultDcMoi(spec);
      this.dcSim =
          new DCMotorSim(LinearSystemId.createDCMotorSystem(kraken, this.moiKgM2, gearing), kraken);
      this.elevatorSim = null;
      this.armSim = null;
      this.armRadPerPosRot = 2.0 * Math.PI;
    }
  }

  private static double resolveDefaultDcMoi(MechanismSpec spec) {
    if (Double.isFinite(spec.moiKgM2()) && spec.moiKgM2() > 0.0) {
      return spec.moiKgM2();
    }
    String lower = (spec.mechanism() != null) ? spec.mechanism().toLowerCase(Locale.ROOT) : "";
    if (lower.contains("shooter") || lower.contains("flywheel")) {
      return DEFAULT_FLYWHEEL_MOI_KGM2;
    }
    return DEFAULT_ROLLER_MOI_KGM2;
  }

  private static double sanitizeNonNegative(double val) {
    return (Double.isFinite(val) && val >= 0.0) ? val : 0.0;
  }

  public SimPlantType getPlantType() {
    return plantType;
  }

  public int getMotorCount() {
    return motorCount;
  }

  public double getMoiKgM2() {
    return moiKgM2;
  }

  /**
   * Injects an instantaneous flywheel velocity droop impulse (e.g., ball energy transfer during a
   * shot) reducing speed magnitude by {@code |deltaRps|} toward zero without reversing spin.
   */
  public void injectShotDroop(double deltaRps) {
    if (!Double.isFinite(deltaRps) || Math.abs(deltaRps) < 1e-9) {
      return;
    }
    double dropRps = Math.abs(deltaRps);
    double currentRps = readVelocityRps();
    double newRps =
        (Math.abs(currentRps) <= dropRps) ? 0.0 : (currentRps - Math.copySign(dropRps, currentRps));
    if (plantType == SimPlantType.DC_MOTOR) {
      dcSim.setState(dcSim.getAngularPositionRad(), newRps * 2.0 * Math.PI);
    } else if (plantType == SimPlantType.ARM_COSINE) {
      armSim.setState(armSim.getAngleRads(), newRps * armRadPerPosRot);
    } else {
      elevatorSim.setState(elevatorSim.getPositionMeters(), newRps * ELEVATOR_METERS_PER_ROTATION);
    }
  }

  /**
   * Sets a continuous external opposing load torque (N*m at mechanism output) for drag/ball load.
   */
  public void setExternalLoadTorqueNm(double loadTorqueNm) {
    this.externalLoadTorqueNm = Double.isFinite(loadTorqueNm) ? loadTorqueNm : 0.0;
  }

  public double getExternalLoadTorqueNm() {
    return externalLoadTorqueNm;
  }

  @Override
  public void setPosition(double positionRotations) {
    if (!Double.isFinite(positionRotations)) {
      stop();
      return;
    }
    if (!closedLoopPos) {
      integralErr = 0.0;
    }
    targetPosRot = MathUtil.clamp(positionRotations, spec.minPosRot(), spec.maxPosRot());
    closedLoopPos = true;
    closedLoopVel = false;
  }

  @Override
  public void setVelocity(double velocityRPS) {
    if (!Double.isFinite(velocityRPS)) {
      stop();
      return;
    }
    if (!closedLoopVel) {
      integralErr = 0.0;
      prevTargetVelRps = readVelocityRps();
      prevVelRps = prevTargetVelRps;
    }
    targetVelRps = velocityRPS;
    closedLoopVel = true;
    closedLoopPos = false;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoopPos = false;
    closedLoopVel = false;
    integralErr = 0.0;
    if (!Double.isFinite(volts)) {
      appliedVolts = 0.0;
      return;
    }
    appliedVolts = MathUtil.clamp(volts, -NOMINAL_RAIL_VOLTS, NOMINAL_RAIL_VOLTS);
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV, double kG) {
    if (!Double.isFinite(kP)
        || kP < 0.0
        || !Double.isFinite(kI)
        || kI < 0.0
        || !Double.isFinite(kD)
        || kD < 0.0
        || !Double.isFinite(kS)
        || kS < 0.0
        || !Double.isFinite(kV)
        || kV < 0.0
        || !Double.isFinite(kG)
        || kG < 0.0) {
      DriverStation.reportWarning(
          "MechanismIOSim[" + spec.mechanism() + "]: ignoring negative or non-finite PID gains.",
          false);
      return;
    }
    this.kP = kP;
    this.kI = kI;
    this.kD = kD;
    this.kS = kS;
    this.kV = kV;
    this.kG = kG;
  }

  @Override
  public void setLoopPeriodSeconds(double loopPeriodSec) {
    if (!Double.isFinite(loopPeriodSec) || loopPeriodSec <= 0.0) {
      throw new IllegalArgumentException(
          "MechanismIOSim loopPeriodSec must be finite and > 0 (got " + loopPeriodSec + ")");
    }
    this.loopPeriodSec = MathUtil.clamp(loopPeriodSec, 0.002, 0.100);
  }

  public double getLoopPeriodSeconds() {
    return loopPeriodSec;
  }

  @Override
  public void stop() {
    closedLoopPos = false;
    closedLoopVel = false;
    integralErr = 0.0;
    targetVelRps = 0.0;
    prevTargetVelRps = 0.0;
    appliedVolts = 0.0;
  }

  @Override
  public boolean resetPosition() {
    integralErr = 0.0;
    if (plantType == SimPlantType.ELEVATOR_STATIC) {
      elevatorSim.setState(0.0, 0.0);
    } else if (plantType == SimPlantType.ARM_COSINE) {
      armSim.setState(0.0, 0.0);
    } else {
      dcSim.setState(0.0, 0.0);
    }
    return true;
  }

  @Override
  public void updateInputs(MechanismIOInputs inputs) {
    double rawRail = batteryVoltageSupplier.getAsDouble();
    double railVolts =
        (Double.isFinite(rawRail) && rawRail >= MIN_RAIL_VOLTS)
            ? MathUtil.clamp(rawRail, MIN_RAIL_VOLTS, 14.0)
            : NOMINAL_RAIL_VOLTS;

    double posRot = readPositionRotations();
    double velRps = readVelocityRps();

    if (closedLoopPos) {
      double err = targetPosRot - posRot;
      integralErr =
          MathUtil.clamp(integralErr + err * loopPeriodSec, -MAX_INTEGRAL_ERR, MAX_INTEGRAL_ERR);
      double gravityFf =
          (plantType == SimPlantType.ARM_COSINE) ? kG * Math.cos(posRot * armRadPerPosRot) : kG;
      double ksTerm = (Math.abs(err) > 1e-3) ? kS * Math.signum(err) : 0.0;
      appliedVolts =
          MathUtil.clamp(
              err * kP + integralErr * kI - velRps * kD + ksTerm + gravityFf,
              -railVolts,
              railVolts);
    } else if (closedLoopVel) {
      double err = targetVelRps - velRps;
      integralErr =
          MathUtil.clamp(integralErr + err * loopPeriodSec, -MAX_INTEGRAL_ERR, MAX_INTEGRAL_ERR);
      double targetAccelRps2 = (targetVelRps - prevTargetVelRps) / loopPeriodSec;
      double measuredAccelRps2 = (velRps - prevVelRps) / loopPeriodSec;
      double ff = kS * Math.signum(targetVelRps) + targetVelRps * kV + targetAccelRps2 * kA;
      appliedVolts =
          MathUtil.clamp(
              ff + err * kP + integralErr * kI - measuredAccelRps2 * kD, -railVolts, railVolts);
      prevTargetVelRps = targetVelRps;
      prevVelRps = velRps;
    }

    double rotorRadPerSec;
    if (plantType == SimPlantType.ARM_COSINE) {
      rotorRadPerSec = armSim.getVelocityRadPerSec() * effectiveGearing;
    } else if (plantType == SimPlantType.ELEVATOR_STATIC) {
      rotorRadPerSec =
          (elevatorSim.getVelocityMetersPerSecond() / ELEVATOR_DRUM_RADIUS_M) * effectiveGearing;
    } else {
      rotorRadPerSec = dcSim.getAngularVelocityRadPerSec() * effectiveGearing;
    }
    double backEmfVolts = rotorRadPerSec / motorModel.KvRadPerSecPerVolt;
    double combinedStatorLimitAmps = Math.max(0.0, spec.statorLimitAmps()) * motorCount;
    double combinedSupplyLimitAmps = Math.max(0.0, spec.supplyLimitAmps()) * motorCount;
    double clampedVolts =
        (Math.abs(appliedVolts) < 1e-9)
            ? 0.0
            : ModuleIOSim.clampVoltageForCurrentLimits(
                appliedVolts,
                backEmfVolts,
                motorModel.rOhms,
                combinedStatorLimitAmps,
                combinedSupplyLimitAmps,
                railVolts);

    double loadTorqueVolts = 0.0;
    if (Math.abs(externalLoadTorqueNm) > 1e-9 && motorModel.KtNMPerAmp > 1e-6) {
      double rotorTorqueNm = externalLoadTorqueNm / effectiveGearing;
      loadTorqueVolts = (rotorTorqueNm / motorModel.KtNMPerAmp) * motorModel.rOhms;
    }
    double plantInputVolts = MathUtil.clamp(clampedVolts - loadTorqueVolts, -railVolts, railVolts);

    double rawTotalCurrentA;
    if (plantType == SimPlantType.ELEVATOR_STATIC) {
      elevatorSim.setInputVoltage(plantInputVolts);
      elevatorSim.update(loopPeriodSec);
      rawTotalCurrentA = elevatorSim.getCurrentDrawAmps();
    } else if (plantType == SimPlantType.ARM_COSINE) {
      armSim.setInputVoltage(plantInputVolts);
      armSim.update(loopPeriodSec);
      rawTotalCurrentA = armSim.getCurrentDrawAmps();
    } else {
      dcSim.setInputVoltage(plantInputVolts);
      dcSim.update(loopPeriodSec);
      rawTotalCurrentA = dcSim.getCurrentDrawAmps();
    }

    inputs.positionRotations = readPositionRotations();
    inputs.velocityRPS = readVelocityRps();
    double perMotorStator =
        Math.min(spec.statorLimitAmps(), Math.abs(rawTotalCurrentA) / motorCount);
    inputs.leaderStatorCurrentA = perMotorStator;
    inputs.followerStatorCurrentA = (motorCount > 1) ? perMotorStator : 0.0;
    inputs.statorCurrentA = perMotorStator * motorCount;
    inputs.supplyCurrentA =
        Math.min(
            combinedSupplyLimitAmps, inputs.statorCurrentA * (Math.abs(clampedVolts) / railVolts));
    inputs.appliedVoltage = clampedVolts;
    inputs.tempCelsius = 25.0;
    inputs.motorConnected = true;
  }

  private double readPositionRotations() {
    if (plantType == SimPlantType.ELEVATOR_STATIC) {
      return elevatorSim.getPositionMeters() / ELEVATOR_METERS_PER_ROTATION;
    } else if (plantType == SimPlantType.ARM_COSINE) {
      return armSim.getAngleRads() / armRadPerPosRot;
    }
    return dcSim.getAngularPositionRotations();
  }

  private double readVelocityRps() {
    if (plantType == SimPlantType.ELEVATOR_STATIC) {
      return elevatorSim.getVelocityMetersPerSecond() / ELEVATOR_METERS_PER_ROTATION;
    } else if (plantType == SimPlantType.ARM_COSINE) {
      return armSim.getVelocityRadPerSec() / armRadPerPosRot;
    }
    return dcSim.getAngularVelocityRPM() / 60.0;
  }
}
