package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * AdvantageKit {@link LoggableInputs} adapter monitoring both the CTRE swerve {@link CANBus} and
 * native roboRIO {@link CANStatus} bus health with deterministic {@link Robot.Mode#REPLAY} parity
 * and one-shot {@link DriverStation#reportWarning} diagnostics on JNI or bus errors.
 */
public class CanBusMonitor {

  public static final int CAN_STATUS_POLL_INTERVAL_LOOPS = 25;

  /** Port supplying CTRE swerve CAN bus status readings. */
  @FunctionalInterface
  public interface SwerveCanStatusPort {
    CANBus.CANBusStatus getStatus();
  }

  /** Port supplying native roboRIO CAN status readings. */
  @FunctionalInterface
  public interface RioCanStatusPort {
    CANStatus getStatus();
  }

  /** Replayable AdvantageKit inputs for swerve and native roboRIO CAN buses. */
  public static class CanBusMonitorInputs implements LoggableInputs {
    public boolean swerveStatusOk = false;
    public double swerveBusUtilization = Double.NaN;
    public int swerveBusOffCount = 0;
    public int swerveTxFullCount = 0;
    public boolean rioStatusOk = false;
    public double rioBusUtilization = Double.NaN;
    public int rioBusOffCount = 0;
    public int rioTxFullCount = 0;

    @Override
    public void toLog(LogTable table) {
      table.put("SwerveStatusOk", swerveStatusOk);
      table.put("SwerveBusUtilization", swerveBusUtilization);
      table.put("SwerveBusOffCount", swerveBusOffCount);
      table.put("SwerveTxFullCount", swerveTxFullCount);
      table.put("RioStatusOk", rioStatusOk);
      table.put("RioBusUtilization", rioBusUtilization);
      table.put("RioBusOffCount", rioBusOffCount);
      table.put("RioTxFullCount", rioTxFullCount);
    }

    @Override
    public void fromLog(LogTable table) {
      swerveStatusOk = table.get("SwerveStatusOk", swerveStatusOk);
      swerveBusUtilization = table.get("SwerveBusUtilization", swerveBusUtilization);
      swerveBusOffCount = table.get("SwerveBusOffCount", swerveBusOffCount);
      swerveTxFullCount = table.get("SwerveTxFullCount", swerveTxFullCount);
      rioStatusOk = table.get("RioStatusOk", rioStatusOk);
      rioBusUtilization = table.get("RioBusUtilization", rioBusUtilization);
      rioBusOffCount = table.get("RioBusOffCount", rioBusOffCount);
      rioTxFullCount = table.get("RioTxFullCount", rioTxFullCount);
    }
  }

  private final Robot.Mode robotMode;
  private final String swerveBusName;
  private final SwerveCanStatusPort swervePort;
  private final RioCanStatusPort rioPort;
  private final CanBusMonitorInputs inputs = new CanBusMonitorInputs();

  private int pollCounter = 0;
  private boolean swerveErrorWarned = false;
  private boolean rioErrorWarned = false;

  public CanBusMonitor(Robot.Mode robotMode, String swerveBusName) {
    this(
        robotMode,
        swerveBusName,
        createSwervePortSafe(robotMode, swerveBusName),
        (robotMode == Robot.Mode.REPLAY) ? null : RobotController::getCANStatus);
  }

  /** Deterministic constructor injecting CAN status ports for unit and fault-injection tests. */
  public CanBusMonitor(
      Robot.Mode robotMode,
      String swerveBusName,
      SwerveCanStatusPort swervePort,
      RioCanStatusPort rioPort) {
    this.robotMode = (robotMode != null) ? robotMode : Robot.Mode.SIM;
    this.swerveBusName = (swerveBusName != null) ? swerveBusName : "";
    this.swervePort = (this.robotMode == Robot.Mode.REPLAY) ? null : swervePort;
    this.rioPort = (this.robotMode == Robot.Mode.REPLAY) ? null : rioPort;
  }

  private static SwerveCanStatusPort createSwervePortSafe(Robot.Mode mode, String canBusName) {
    if (mode == Robot.Mode.REPLAY || canBusName == null || canBusName.isBlank()) {
      return null;
    }
    try {
      CANBus bus = new CANBus(canBusName);
      return bus::getStatus;
    } catch (RuntimeException | LinkageError ex) {
      DriverStation.reportWarning(
          "CanBusMonitor: CANBus handle unavailable for '" + canBusName + "': " + ex.getMessage(),
          false);
      return null;
    }
  }

  /** Polls CAN status on live/sim modes (throttled to 2 Hz) and logs replayable telemetry. */
  public void periodic() {
    if (robotMode != Robot.Mode.REPLAY) {
      if (pollCounter == 0) {
        pollHardwareOnce();
      }
      pollCounter = (pollCounter + 1) % CAN_STATUS_POLL_INTERVAL_LOOPS;
    }
    Logger.processInputs("Drive/CanBus", inputs);
    publishOutputs();
  }

  /** Forces an immediate hardware status poll (useful for deterministic unit tests). */
  public void pollNow() {
    if (robotMode != Robot.Mode.REPLAY) {
      pollHardwareOnce();
    }
    Logger.processInputs("Drive/CanBus", inputs);
    publishOutputs();
  }

  private void pollHardwareOnce() {
    if (swervePort != null) {
      try {
        CANBus.CANBusStatus status = swervePort.getStatus();
        StatusCode code = (status != null) ? status.Status : null;
        if (status != null && code != null && code.isOK()) {
          inputs.swerveStatusOk = true;
          inputs.swerveBusUtilization =
              Float.isFinite(status.BusUtilization)
                  ? MathUtil.clamp(status.BusUtilization, 0.0, 1.0)
                  : Double.NaN;
          inputs.swerveBusOffCount = status.BusOffCount;
          inputs.swerveTxFullCount = status.TxFullCount;
        } else {
          inputs.swerveStatusOk = false;
          inputs.swerveBusUtilization = Double.NaN;
          inputs.swerveBusOffCount = (status != null) ? status.BusOffCount : 0;
          inputs.swerveTxFullCount = (status != null) ? status.TxFullCount : 0;
          warnSwerveOnce(
              "CanBusMonitor: swerve CAN bus '"
                  + swerveBusName
                  + "' reported status "
                  + ((code != null) ? code.name() : "NULL"));
        }
      } catch (RuntimeException | LinkageError ex) {
        inputs.swerveStatusOk = false;
        inputs.swerveBusUtilization = Double.NaN;
        warnSwerveOnce(
            "CanBusMonitor: failed to query swerve CAN bus '"
                + swerveBusName
                + "': "
                + ex.getMessage());
      }
    } else {
      inputs.swerveStatusOk = false;
      inputs.swerveBusUtilization = Double.NaN;
    }

    if (rioPort != null) {
      try {
        CANStatus rioStatus = rioPort.getStatus();
        if (rioStatus != null) {
          inputs.rioStatusOk = true;
          inputs.rioBusUtilization =
              Double.isFinite(rioStatus.percentBusUtilization)
                  ? MathUtil.clamp(rioStatus.percentBusUtilization, 0.0, 1.0)
                  : Double.NaN;
          inputs.rioBusOffCount = rioStatus.busOffCount;
          inputs.rioTxFullCount = rioStatus.txFullCount;
        } else {
          inputs.rioStatusOk = false;
          inputs.rioBusUtilization = Double.NaN;
          warnRioOnce("CanBusMonitor: roboRIO CANStatus returned null.");
        }
      } catch (RuntimeException | LinkageError ex) {
        inputs.rioStatusOk = false;
        inputs.rioBusUtilization = Double.NaN;
        warnRioOnce("CanBusMonitor: failed to query roboRIO CANStatus: " + ex.getMessage());
      }
    }
  }

  private void publishOutputs() {
    Logger.recordOutput("Drive/CanBusStatusOk", inputs.swerveStatusOk);
    Logger.recordOutput("Drive/CanBusUtilization", inputs.swerveBusUtilization);
    double swervePct =
        Double.isFinite(inputs.swerveBusUtilization)
            ? MathUtil.clamp(inputs.swerveBusUtilization * 100.0, 0.0, 100.0)
            : Double.NaN;
    Logger.recordOutput("Drive/CanBusUtilizationPct", swervePct);
    Logger.recordOutput("Drive/CanBusOffCount", inputs.swerveBusOffCount);
    Logger.recordOutput("Drive/CanBusTxFullCount", inputs.swerveTxFullCount);

    double rioPct =
        Double.isFinite(inputs.rioBusUtilization)
            ? MathUtil.clamp(inputs.rioBusUtilization * 100.0, 0.0, 100.0)
            : Double.NaN;
    Logger.recordOutput("Drive/RioCanUtilizationPct", rioPct);
    Logger.recordOutput("Drive/RioCanBusOffCount", inputs.rioBusOffCount);
    Logger.recordOutput("Drive/RioCanTxFullCount", inputs.rioTxFullCount);
  }

  private void warnSwerveOnce(String message) {
    if (!swerveErrorWarned) {
      swerveErrorWarned = true;
      DriverStation.reportWarning(message, false);
    }
  }

  private void warnRioOnce(String message) {
    if (!rioErrorWarned) {
      rioErrorWarned = true;
      DriverStation.reportWarning(message, false);
    }
  }

  public boolean isSwerveStatusOk() {
    return inputs.swerveStatusOk;
  }

  public double getSwerveBusUtilization() {
    return inputs.swerveBusUtilization;
  }

  public int getSwerveBusOffCount() {
    return inputs.swerveBusOffCount;
  }

  public int getSwerveTxFullCount() {
    return inputs.swerveTxFullCount;
  }

  public boolean isRioStatusOk() {
    return inputs.rioStatusOk;
  }

  public double getRioBusUtilization() {
    return inputs.rioBusUtilization;
  }

  public int getRioBusOffCount() {
    return inputs.rioBusOffCount;
  }

  public int getRioTxFullCount() {
    return inputs.rioTxFullCount;
  }

  public boolean hasWarnedSwerveError() {
    return swerveErrorWarned;
  }

  public boolean hasWarnedRioError() {
    return rioErrorWarned;
  }

  public CanBusMonitorInputs getInputs() {
    return inputs;
  }
}
