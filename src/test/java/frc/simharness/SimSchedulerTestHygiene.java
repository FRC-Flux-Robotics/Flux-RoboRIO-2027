package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import java.lang.reflect.Field;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

/**
 * Shared per-test {@link CommandScheduler} hygiene helper preventing subsystem leaks across JUnit
 * tests.
 */
final class SimSchedulerTestHygiene {

  private SimSchedulerTestHygiene() {}

  static void cleanupAndAssertZeroSubsystems() {
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.getDefaultButtonLoop().clear();
    scheduler.clearComposedCommands();
    scheduler.unregisterAllSubsystems();
    assertZeroRegisteredSubsystems();
    Logger.end();
    SimHooks.resumeTiming();
    FieldPositions.setAllianceOverride(null);
    FieldPositions.setActiveFrame(FieldFrame.DEFAULT);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  static int registeredSubsystemCount() {
    CommandScheduler scheduler = CommandScheduler.getInstance();
    try {
      Field subsystemsField = CommandScheduler.class.getDeclaredField("m" + "_subsystems");
      subsystemsField.setAccessible(true);
      Map<?, ?> registered = (Map<?, ?>) subsystemsField.get(scheduler);
      return registered.size();
    } catch (ReflectiveOperationException ex) {
      throw new AssertionError("Failed to inspect CommandScheduler subsystem registry", ex);
    }
  }

  private static void assertZeroRegisteredSubsystems() {
    int count = registeredSubsystemCount();
    assertTrue(
        count == 0, "Expected zero registered subsystems after cleanup (leaked=" + count + ")");
  }
}
