package frc.lib.util;

import edu.wpi.first.wpilibj.Timer;
import java.util.concurrent.atomic.AtomicLong;
import org.littletonrobotics.junction.Logger;

/** Lightweight per-section loop profiler that logs elapsed ms via AdvantageKit. */
public final class LoggedTracer {

  private static final AtomicLong LAST_TIMESTAMP_BITS =
      new AtomicLong(Double.doubleToRawLongBits(0.0));

  private LoggedTracer() {}

  public static void reset() {
    LAST_TIMESTAMP_BITS.set(Double.doubleToRawLongBits(Timer.getFPGATimestamp()));
  }

  public static void trace(String section) {
    double now = Timer.getFPGATimestamp();
    double prev =
        Double.longBitsToDouble(LAST_TIMESTAMP_BITS.getAndSet(Double.doubleToRawLongBits(now)));
    Logger.recordOutput("Performance/" + section + "Ms", (now - prev) * 1000.0);
  }
}
