package frc.lib.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.lib.drive.ModuleIO.ModuleIOInputs;
import org.littletonrobotics.junction.Logger;

/**
 * Per-corner swerve module wrapper handling angle optimization, cosine velocity scaling, 250 Hz
 * odometry position pool updates (zero steady-state per-loop allocations), and AdvantageKit
 * logging.
 */
public class Module {
  public static final double STEER_DEADBAND_SPEED_MPS = 0.05;
  public static final double STEER_ANGLE_DEADBAND_RAD = Math.toRadians(0.3);

  private final ModuleIO io;
  private final ModuleIOInputs inputs = new ModuleIOInputs();
  private final String logKey;
  private final double wheelRadiusMeters;
  private SwerveModulePosition[] odometryPool = new SwerveModulePosition[0];
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[0];

  public Module(ModuleIO io, int index, double wheelRadiusMeters) {
    this.io = io;
    this.logKey = "Drive/Module" + index;
    this.wheelRadiusMeters = wheelRadiusMeters;
    // Drive.periodic() reads timestamps from Module0 only; avoid duplicating 250 Hz arrays 4x.
    this.inputs.logOdometryTimestamps = (index == 0);
  }

  /**
   * Drains raw hardware/sim inputs into {@link ModuleIOInputs}. Invoked by {@link Drive} inside its
   * atomic odometry snapshot lock before {@link #processLoggedInputs()}.
   */
  public void updateInputs() {
    io.updateInputs(inputs);
  }

  /**
   * Processes AdvantageKit inputs and updates the pre-allocated 250 Hz {@link SwerveModulePosition}
   * array without allocating new position objects in steady state.
   */
  public void processLoggedInputs() {
    Logger.processInputs(logKey, inputs);

    int sampleCount =
        Math.min(inputs.odometryDrivePositionsRad.length, inputs.odometryTurnPositions.length);
    if (sampleCount > odometryPool.length) {
      SwerveModulePosition[] grown = new SwerveModulePosition[sampleCount];
      System.arraycopy(odometryPool, 0, grown, 0, odometryPool.length);
      for (int i = odometryPool.length; i < sampleCount; i++) {
        grown[i] = new SwerveModulePosition();
      }
      odometryPool = grown;
    }
    if (odometryPositions.length != sampleCount) {
      odometryPositions = new SwerveModulePosition[sampleCount];
      System.arraycopy(odometryPool, 0, odometryPositions, 0, sampleCount);
    }
    for (int i = 0; i < sampleCount; i++) {
      odometryPositions[i].distanceMeters = inputs.odometryDrivePositionsRad[i] * wheelRadiusMeters;
      odometryPositions[i].angle = inputs.odometryTurnPositions[i];
    }
  }

  /** Updates module inputs and reconstructs the 250 Hz {@link SwerveModulePosition} array. */
  public void periodic() {
    updateInputs();
    processLoggedInputs();
  }

  /**
   * Optimizes and commands the desired state with cosine velocity scaling and 0.3 deg steer
   * deadband.
   */
  public void runSetpoint(SwerveModuleState state) {
    Rotation2d currentAngle = getAngle();
    state.optimize(currentAngle);
    state.cosineScale(currentAngle);
    io.setDriveVelocity(state.speedMetersPerSecond / wheelRadiusMeters);
    double angleErrRad =
        Math.abs(MathUtil.angleModulus(state.angle.minus(currentAngle).getRadians()));
    if (Math.abs(state.speedMetersPerSecond) < STEER_DEADBAND_SPEED_MPS
        && angleErrRad <= STEER_ANGLE_DEADBAND_RAD) {
      return;
    }
    io.setTurnPosition(state.angle);
  }

  public void stop() {
    io.stop();
  }

  public void setLoopPeriodSeconds(double loopPeriodSec) {
    io.setLoopPeriodSeconds(loopPeriodSec);
  }

  public void setDriveKp(double kP) {
    io.setDriveKp(kP);
  }

  /** Commands open-loop drive voltage while holding steer at 0 deg for translation SysId. */
  public void runDriveCharacterization(double volts) {
    io.setTurnPosition(Rotation2d.kZero);
    io.setDriveOpenLoop(volts);
  }

  /** Commands open-loop steer voltage with drive stopped for steer SysId. */
  public void runSteerCharacterization(double volts) {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(volts);
  }

  /** Commands open-loop drive voltage tangent to the chassis circle for rotation SysId. */
  public void runRotationCharacterization(Rotation2d tangentAngle, double volts) {
    io.setTurnPosition(tangentAngle);
    io.setDriveOpenLoop(volts);
  }

  public double getWheelPositionRad() {
    return inputs.drivePositionRad;
  }

  public double getWheelVelocityRadPerSec() {
    return inputs.driveVelocityRadPerSec;
  }

  public double getDriveAppliedVolts() {
    return inputs.driveAppliedVolts;
  }

  public double getTurnAppliedVolts() {
    return inputs.turnAppliedVolts;
  }

  public double getTurnVelocityRadPerSec() {
    return inputs.turnVelocityRadPerSec;
  }

  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  public double getPositionMeters() {
    return inputs.drivePositionRad * wheelRadiusMeters;
  }

  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * wheelRadiusMeters;
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  public double getDriveStatorCurrentAmps() {
    return inputs.driveStatorCurrentAmps;
  }

  public double getTurnStatorCurrentAmps() {
    return inputs.turnStatorCurrentAmps;
  }

  public void warmup() {
    io.warmup();
  }

  public double getTotalSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentAmps + inputs.turnSupplyCurrentAmps;
  }

  public boolean isConnected() {
    return inputs.driveConnected && inputs.turnConnected;
  }

  public boolean isTurnEncoderMagnetHealthy() {
    return inputs.turnEncoderMagnetHealthy;
  }
}
