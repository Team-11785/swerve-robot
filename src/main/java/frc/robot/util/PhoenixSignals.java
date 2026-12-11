package frc.robot.util;

import com.ctre.phoenix6.BaseStatusSignal;
import java.util.Arrays;

/**
 * Keeps every Phoenix status signal the robot reads, so they can all be refreshed with a single CAN
 * call at the start of each loop instead of one call per device.
 */
public final class PhoenixSignals {
  private static BaseStatusSignal[] registeredSignals = new BaseStatusSignal[0];

  private PhoenixSignals() {}

  /** Adds signals to the once-per-loop refresh. Call this from IO constructors. */
  public static void register(BaseStatusSignal... signals) {
    int oldLength = registeredSignals.length;
    registeredSignals = Arrays.copyOf(registeredSignals, oldLength + signals.length);
    System.arraycopy(signals, 0, registeredSignals, oldLength, signals.length);
  }

  /** Refreshes every registered signal. Call this once per loop, before the scheduler runs. */
  public static void refreshAll() {
    if (registeredSignals.length > 0) {
      BaseStatusSignal.refreshAll(registeredSignals);
    }
  }
}
