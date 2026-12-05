package frc.lib.mechanism;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.MechanismIO.MechanismIOInputs;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Generic config-driven velocity mechanism subsystem backed by {@link MechanismIO} with {@link
 * LoggedTunableNumber} PID/feedforward gains.
 */
public class VelocityMechanism extends SubsystemBase {

  private final MechanismIO io;
  private final MechanismSpec spec;
  private final MechanismIOInputs inputs = new MechanismIOInputs();

  private final LoggedTunableNumber kP;
  private final LoggedTunableNumber kI;
  private final LoggedTunableNumber kD;
  private final LoggedTunableNumber kS;
  private final LoggedTunableNumber kV;

  private double targetVelocityRps = 0.0;
  private final double toleranceRps;

  public VelocityMechanism(MechanismIO io, MechanismSpec spec) {
    this(io, spec, 2.0);
  }

  public VelocityMechanism(MechanismIO io, MechanismSpec spec, double toleranceRps) {
    if (io == null) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("VelocityMechanism io must not be null");
    }
    if (spec == null) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("VelocityMechanism spec must not be null");
    }
    if (!Double.isFinite(toleranceRps) || toleranceRps <= 0.0) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException(
          "VelocityMechanism toleranceRps must be finite and > 0 (got " + toleranceRps + ")");
    }
    this.io = io;
    this.spec = spec;
    this.toleranceRps = toleranceRps;

    String prefix = spec.mechanism();
    kP = new LoggedTunableNumber(prefix + "/kP", spec.kP());
    kI = new LoggedTunableNumber(prefix + "/kI", spec.kI());
    kD = new LoggedTunableNumber(prefix + "/kD", spec.kD());
    kS = new LoggedTunableNumber(prefix + "/kS", spec.kS());
    kV = new LoggedTunableNumber(prefix + "/kV", spec.kV());
  }

  @Override
  public void periodic() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        vals -> {
          for (double gain : vals) {
            if (!Double.isFinite(gain) || gain < 0.0) {
              DriverStation.reportWarning(
                  "VelocityMechanism["
                      + spec.mechanism()
                      + "]: ignoring negative or non-finite tunable PID gain.",
                  false);
              return;
            }
          }
          io.setPID(vals[0], vals[1], vals[2], vals[3], vals[4], 0.0);
        },
        kP,
        kI,
        kD,
        kS,
        kV);

    io.updateInputs(inputs);
    Logger.processInputs(spec.mechanism(), inputs);
    Logger.recordOutput(spec.mechanism() + "/TargetVelocityRPS", targetVelocityRps);
    Logger.recordOutput(spec.mechanism() + "/AtTarget", atTarget());
  }

  /** Commands the mechanism to a target velocity in rotations per second (RPS). */
  public void setVelocity(double velocityRPS) {
    if (!Double.isFinite(velocityRPS)) {
      stop();
      return;
    }
    targetVelocityRps = velocityRPS;
    io.setVelocity(velocityRPS);
  }

  /** Commands open-loop voltage directly (e.g., for FaultSupervisor reverse dejam pulse). */
  public void setVoltage(double volts) {
    targetVelocityRps = 0.0;
    if (!Double.isFinite(volts)) {
      io.stop();
      return;
    }
    io.setVoltage(volts);
  }

  public void stop() {
    targetVelocityRps = 0.0;
    io.stop();
  }

  public boolean atTarget() {
    return Math.abs(getVelocity() - targetVelocityRps) <= toleranceRps;
  }

  public double getVelocity() {
    return inputs.velocityRPS;
  }

  public double getPosition() {
    return inputs.positionRotations;
  }

  public double getStatorCurrentAmps() {
    return inputs.statorCurrentA;
  }

  /** Returns peak per-motor stator current so dual-motor mechanisms are checked per motor. */
  public double getMaxMotorStatorCurrentAmps() {
    double leader = Math.abs(inputs.leaderStatorCurrentA);
    double follower = Math.abs(inputs.followerStatorCurrentA);
    if (leader > 0.0 || follower > 0.0) {
      return Math.max(leader, follower);
    }
    int motorCount = (spec.followerMotorId() >= 0) ? 2 : 1;
    return Math.abs(inputs.statorCurrentA) / motorCount;
  }

  public double getSupplyCurrentAmps() {
    return inputs.supplyCurrentA;
  }

  public double getAppliedVoltage() {
    return inputs.appliedVoltage;
  }

  public boolean isConnected() {
    return inputs.motorConnected;
  }

  public double getTargetVelocity() {
    return targetVelocityRps;
  }

  public MechanismSpec getSpec() {
    return spec;
  }
}
