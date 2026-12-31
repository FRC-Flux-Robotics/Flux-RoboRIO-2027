package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.drive.Drive;
import frc.lib.safety.BatteryMonitor;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.VirtualBatterySim;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * Coordinates battery telemetry, {@link VirtualBatterySim} load coupling across simulated drive and
 * mechanism supply currents, replayable roboRIO bus voltage fallback when the inline CAN fuel gauge
 * is absent, and {@link FaultSupervisor} brownout load-shedding.
 */
public class PowerProtectionLoop {

  /** Replayable AdvantageKit inputs capturing roboRIO bus voltage for {@link Robot.Mode#REPLAY}. */
  public static class RioPowerInputs implements LoggableInputs {
    public double rioBatteryVoltageV = 12.0;
    public double simBatteryVoltageV = Double.NaN;

    @Override
    public void toLog(LogTable table) {
      table.put("BatteryVoltageV", rioBatteryVoltageV);
      table.put("SimBatteryVoltageV", simBatteryVoltageV);
    }

    @Override
    public void fromLog(LogTable table) {
      rioBatteryVoltageV = table.get("BatteryVoltageV", rioBatteryVoltageV);
      simBatteryVoltageV = table.get("SimBatteryVoltageV", simBatteryVoltageV);
    }
  }

  private final RioPowerInputs rioInputs = new RioPowerInputs();
  private double lastEffectiveBatteryVoltageV = 12.0;

  /**
   * Executes one battery-protection cycle: polls {@link BatteryMonitor}, updates {@link
   * VirtualBatterySim} with drive + all simulated mechanism currents in SIM/Ghost mode (never
   * substituting {@link VirtualBatterySim} in {@link Robot.Mode#REPLAY}), and applies dynamic
   * stator/steer fault limits to {@link Drive}.
   */
  public void update(
      Drive drive,
      Superstructure superstructure,
      BatteryMonitor batteryMonitor,
      VirtualBatterySim virtualBatterySim,
      FaultSupervisor faultSupervisor,
      Robot.Mode robotMode,
      boolean ghostSuperstructureActive) {
    batteryMonitor.periodic();

    boolean forceSimIo = (robotMode == Robot.Mode.SIM);
    boolean useSimVoltage = forceSimIo || !RobotBase.isReal();
    if (robotMode != Robot.Mode.REPLAY) {
      rioInputs.rioBatteryVoltageV = RobotController.getBatteryVoltage();
      double mechSupplyAmps =
          (forceSimIo || ghostSuperstructureActive)
              ? superstructure.getTotalMechanismSupplyCurrentAmps()
              : 0.0;
      double simVBat = virtualBatterySim.update(drive.getTotalSupplyCurrentAmps(), mechSupplyAmps);
      rioInputs.simBatteryVoltageV = useSimVoltage ? simVBat : Double.NaN;
    }
    Logger.processInputs("Power/RoboRio", rioInputs);

    double effectiveVBat;
    if (robotMode == Robot.Mode.REPLAY) {
      // Match REAL/SIM selection: never substitute the inline CAN gauge voltage in replay because
      // REAL drives FaultSupervisor from roboRIO bus voltage (RS-24 / R4); SIM replays the logged
      // VirtualBatterySim terminal voltage instead of RobotController's default.
      if (Double.isFinite(rioInputs.simBatteryVoltageV) && rioInputs.simBatteryVoltageV > 0.0) {
        effectiveVBat = rioInputs.simBatteryVoltageV;
      } else {
        effectiveVBat =
            (Double.isFinite(rioInputs.rioBatteryVoltageV) && rioInputs.rioBatteryVoltageV > 0.0)
                ? rioInputs.rioBatteryVoltageV
                : RobotController.getBatteryVoltage();
      }
    } else {
      effectiveVBat =
          selectEffectiveBatteryVoltage(
              forceSimIo,
              RobotBase.isReal(),
              rioInputs.rioBatteryVoltageV,
              rioInputs.simBatteryVoltageV);
    }

    double effectiveRintMohm =
        selectEffectiveRintMilliOhms(
            batteryMonitor.isConnected(),
            batteryMonitor.getInternalResistanceMilliOhms(),
            batteryMonitor.getNominalRintMilliOhms());
    faultSupervisor.updateBatteryProtection(
        effectiveVBat, effectiveRintMohm, drive.getLoopPeriodSeconds());
    drive.applyBatteryProtection(faultSupervisor);
    drive.setMaxAccelerationScale(drive.getBrownoutDemandScale());

    lastEffectiveBatteryVoltageV = effectiveVBat;
    Logger.recordOutput("Power/EffectiveBatteryVoltageV", effectiveVBat);
  }

  /**
   * Selects active battery voltage for {@link FaultSupervisor}: real hardware uses physical roboRIO
   * voltage even when Ghost Superstructure mode is active, while pure desktop simulation uses
   * {@link VirtualBatterySim}.
   */
  public static double selectEffectiveBatteryVoltage(
      boolean forceSimIo,
      boolean isRealRobot,
      double realBatteryVoltageV,
      double simBatteryVoltageV) {
    return (!forceSimIo && isRealRobot) ? realBatteryVoltageV : simBatteryVoltageV;
  }

  /**
   * Selects battery internal resistance (mOhm) for {@link FaultSupervisor}: trusts measured CAN
   * fuel-gauge {@code R_int} whenever connected so weak batteries still derate.
   */
  public static double selectEffectiveRintMilliOhms(
      boolean batteryConnected, double batteryGaugeRintMilliOhms, double nominalCsvRintMilliOhms) {
    return batteryConnected ? batteryGaugeRintMilliOhms : nominalCsvRintMilliOhms;
  }

  public double getLastEffectiveBatteryVoltageV() {
    return lastEffectiveBatteryVoltageV;
  }

  public RioPowerInputs getRioInputs() {
    return rioInputs;
  }
}
