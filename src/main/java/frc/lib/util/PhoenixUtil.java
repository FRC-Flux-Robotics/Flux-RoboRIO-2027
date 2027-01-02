package frc.lib.util;

import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.function.BiFunction;
import java.util.function.Supplier;

/**
 * Utility methods for CTRE Phoenix 6 hardware configuration with a bounded boot wall-clock budget
 * so offline/faulted CAN buses never stall robotInit() across multiple devices.
 */
public final class PhoenixUtil {
  /** Default total wall-clock budget (seconds) shared across boot-time CTRE config retries. */
  public static final double DEFAULT_CAN_CONFIG_BUDGET_SECONDS = 3.0;

  /** Bounded per-call CTRE configurator timeout (seconds). */
  public static final double DEFAULT_CAN_CALL_TIMEOUT_SECONDS = 0.100;

  private static final long RETRY_SLEEP_MS = 25L;

  private static final class BudgetState {
    volatile double configBudgetSeconds = DEFAULT_CAN_CONFIG_BUDGET_SECONDS;
    volatile long budgetStartNanos = System.nanoTime();
    volatile int skippedCalls = 0;
    volatile int failedCalls = 0;
    volatile boolean budgetWarningReported = false;
    volatile String firstFailureMessage = "";
    volatile String lastFailureMessage = "";
    volatile BiFunction<String, Supplier<StatusCode>, StatusCode> callInterceptor = null;
  }

  private static final BudgetState STATE = new BudgetState();

  private PhoenixUtil() {}

  /**
   * Starts or refreshes the boot CAN configuration retry budget immediately before hardware init
   * phases (e.g., after slow {@code AprilTagFieldLayout} loads).
   */
  public static void beginCanInitBudget() {
    beginCanInitBudget(DEFAULT_CAN_CONFIG_BUDGET_SECONDS);
  }

  public static void beginCanInitBudget(double budgetSeconds) {
    STATE.configBudgetSeconds = Math.max(0.0, budgetSeconds);
    STATE.budgetStartNanos = System.nanoTime();
    STATE.budgetWarningReported = false;
  }

  /**
   * Retries a CTRE configuration call until it succeeds, max attempts are exhausted, or the shared
   * boot {@code CanConfigBudget} expires. Always executes at least 1 attempt so motor current and
   * soft limits are never silently skipped after slow boot phases.
   */
  public static StatusCode tryUntilOk(Supplier<StatusCode> configCall, int maxAttempts) {
    return tryUntilOk("CTREConfig", configCall, maxAttempts);
  }

  /** Clears recorded boot failures without removing a test call interceptor. */
  public static void resetBootFailures() {
    STATE.skippedCalls = 0;
    STATE.failedCalls = 0;
    STATE.budgetWarningReported = false;
    STATE.firstFailureMessage = "";
    STATE.lastFailureMessage = "";
  }

  /** Formats a concise actionable failure string for a named CTRE call. */
  public static String formatFailure(String label, StatusCode status) {
    return label + " failed (" + status + ")";
  }

  /**
   * Retries an optional CTRE call whose failure has a valid fallback. Logs a warning on failure
   * without incrementing {@link #getFailedConfigCallCount()} or latching the boot failure reason.
   */
  public static StatusCode tryOptionalUntilOk(
      String label, Supplier<StatusCode> configCall, int maxAttempts) {
    return executeWithRetry(label, configCall, maxAttempts, false);
  }

  /**
   * Retries a named CTRE configuration call under the shared boot {@code CanConfigBudget}. Always
   * performs at least 1 attempt even if the retry budget has elapsed, skipping only subsequent
   * retries when out of budget, and reports any final failure loudly to Driver Station.
   */
  public static StatusCode tryUntilOk(
      String label, Supplier<StatusCode> configCall, int maxAttempts) {
    return executeWithRetry(label, configCall, maxAttempts, true);
  }

  private static StatusCode executeWithRetry(
      String label, Supplier<StatusCode> configCall, int maxAttempts, boolean recordAsFailure) {
    int attempts = Math.max(1, maxAttempts);
    BiFunction<String, Supplier<StatusCode>, StatusCode> interceptor = STATE.callInterceptor;
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < attempts; i++) {
      if (i > 0 && getRemainingConfigBudgetSeconds() <= 0.0) {
        STATE.skippedCalls++;
        reportBudgetExhaustedOnce(label);
        break;
      }
      status = (interceptor != null) ? interceptor.apply(label, configCall) : configCall.get();
      if (status.isOK()) {
        return status;
      }
      if (i + 1 < attempts) {
        if (getRemainingConfigBudgetSeconds() <= 0.0) {
          STATE.skippedCalls++;
          reportBudgetExhaustedOnce(label);
          break;
        }
        try {
          Thread.sleep(RETRY_SLEEP_MS);
        } catch (InterruptedException e) {
          Thread.currentThread().interrupt();
          break;
        }
      }
    }
    if (!status.isOK()) {
      String summary = formatFailure(label, status);
      if (recordAsFailure) {
        STATE.failedCalls++;
        String msg =
            "PhoenixUtil CAN config FAILED for '"
                + label
                + "' (status="
                + status
                + "); device may retain unsafe defaults.";
        if (STATE.firstFailureMessage.isEmpty()) {
          STATE.firstFailureMessage = summary;
        }
        STATE.lastFailureMessage = msg;
        DriverStation.reportError(msg, false);
      } else {
        DriverStation.reportWarning(
            "PhoenixUtil optional CAN call " + summary + "; using fallback if configured.", false);
      }
    }
    return status;
  }

  public static double getRemainingConfigBudgetSeconds() {
    double elapsedSec = (System.nanoTime() - STATE.budgetStartNanos) / 1e9;
    return Math.max(0.0, STATE.configBudgetSeconds - elapsedSec);
  }

  public static int getSkippedConfigCallCount() {
    return STATE.skippedCalls;
  }

  public static int getFailedConfigCallCount() {
    return STATE.failedCalls;
  }

  public static String getFirstFailureMessage() {
    return STATE.firstFailureMessage;
  }

  public static String getLastFailureMessage() {
    return STATE.lastFailureMessage;
  }

  /** Installs or clears a test-only interceptor around CTRE configuration and frequency calls. */
  public static void setCallInterceptorForTest(
      BiFunction<String, Supplier<StatusCode>, StatusCode> interceptor) {
    STATE.callInterceptor = interceptor;
  }

  /** Resets the shared boot config budget (intended for isolated unit/sim test suites). */
  public static void resetConfigBudgetForTest() {
    resetConfigBudgetForTest(DEFAULT_CAN_CONFIG_BUDGET_SECONDS);
  }

  public static void resetConfigBudgetForTest(double budgetSeconds) {
    STATE.configBudgetSeconds = Math.max(0.0, budgetSeconds);
    STATE.budgetStartNanos = System.nanoTime();
    STATE.callInterceptor = null;
    resetBootFailures();
  }

  private static void reportBudgetExhaustedOnce(String label) {
    if (!STATE.budgetWarningReported) {
      STATE.budgetWarningReported = true;
      DriverStation.reportWarning(
          "PhoenixUtil CAN config budget ("
              + STATE.configBudgetSeconds
              + " s) exhausted before completing '"
              + label
              + "'; skipping remaining retries.",
          false);
    }
  }
}
