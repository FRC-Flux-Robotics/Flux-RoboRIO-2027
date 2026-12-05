package frc.lib.util;

import com.ctre.phoenix6.BaseStatusSignal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Centralized CAN signal registry — collects all StatusSignals across subsystems and refreshes them
 * in a single {@code BaseStatusSignal.refreshAll()} call per bus, reducing CAN round-trips.
 */
public final class PhoenixSignals {
  private PhoenixSignals() {}

  private static final AtomicInteger NEXT_GROUP_ID = new AtomicInteger(0);
  private static final Map<String, List<BaseStatusSignal>> BUS_BUCKETS = new LinkedHashMap<>();
  private static final Map<Integer, GroupInfo> GROUPS = new HashMap<>();
  private static final Map<String, BaseStatusSignal[]> CACHED_ARRAYS = new HashMap<>();
  private static final AtomicBoolean DIRTY = new AtomicBoolean(true);

  private static final class GroupInfo {
    final String busName;
    final BaseStatusSignal[] signals;
    boolean lastOk = false;

    GroupInfo(String busName, BaseStatusSignal[] signals) {
      this.busName = busName;
      this.signals = signals;
    }
  }

  /** Registers signals for batch refresh. Call from IO constructors. */
  public static synchronized int register(String busName, BaseStatusSignal... signals) {
    if (busName == null) {
      throw new IllegalArgumentException("busName must not be null");
    }
    if (signals == null || signals.length == 0) {
      throw new IllegalArgumentException("signals must not be null or empty");
    }

    int groupId = NEXT_GROUP_ID.getAndIncrement();
    BUS_BUCKETS.computeIfAbsent(busName, k -> new ArrayList<>()).addAll(Arrays.asList(signals));
    GROUPS.put(groupId, new GroupInfo(busName, signals.clone()));
    DIRTY.set(true);
    return groupId;
  }

  /**
   * Unregisters a signal group previously returned by {@link #register(String,
   * BaseStatusSignal...)}, removing its signals from the batch refresh bucket so closed IO adapters
   * never leak stale signals or cause bus timeouts.
   */
  public static synchronized boolean unregister(int groupId) {
    GroupInfo removed = GROUPS.remove(groupId);
    if (removed == null) {
      return false;
    }
    List<BaseStatusSignal> bucket = BUS_BUCKETS.get(removed.busName);
    if (bucket != null) {
      for (BaseStatusSignal sig : removed.signals) {
        for (int i = 0; i < bucket.size(); i++) {
          if (bucket.get(i) == sig) {
            bucket.remove(i);
            break;
          }
        }
      }
      if (bucket.isEmpty()) {
        BUS_BUCKETS.remove(removed.busName);
      }
    }
    DIRTY.set(true);
    return true;
  }

  /** Refreshes all registered signals — one CAN round-trip per bus. */
  public static synchronized void refreshAll() {
    if (GROUPS.isEmpty()) {
      return;
    }

    if (DIRTY.getAndSet(false)) {
      CACHED_ARRAYS.clear();
      for (var entry : BUS_BUCKETS.entrySet()) {
        List<BaseStatusSignal> signals = entry.getValue();
        if (!signals.isEmpty()) {
          CACHED_ARRAYS.put(entry.getKey(), signals.toArray(new BaseStatusSignal[0]));
        }
      }
    }

    for (BaseStatusSignal[] busSignals : CACHED_ARRAYS.values()) {
      BaseStatusSignal.refreshAll(busSignals);
    }

    for (GroupInfo group : GROUPS.values()) {
      boolean ok = true;
      for (BaseStatusSignal signal : group.signals) {
        if (!signal.getStatus().isOK()) {
          ok = false;
          break;
        }
      }
      group.lastOk = ok;
    }
  }

  public static synchronized boolean isOK(int groupId) {
    GroupInfo info = GROUPS.get(groupId);
    return info != null && info.lastOk;
  }

  public static synchronized int signalCount() {
    int count = 0;
    for (List<BaseStatusSignal> signals : BUS_BUCKETS.values()) {
      count += signals.size();
    }
    return count;
  }

  /** Returns a snapshot of all StatusSignals registered for 50 Hz batch refresh. */
  public static synchronized List<BaseStatusSignal> getRegisteredSignals() {
    List<BaseStatusSignal> out = new ArrayList<>();
    for (List<BaseStatusSignal> signals : BUS_BUCKETS.values()) {
      out.addAll(signals);
    }
    return List.copyOf(out);
  }

  public static synchronized void reset() {
    NEXT_GROUP_ID.set(0);
    BUS_BUCKETS.clear();
    GROUPS.clear();
    CACHED_ARRAYS.clear();
    DIRTY.set(true);
  }
}
