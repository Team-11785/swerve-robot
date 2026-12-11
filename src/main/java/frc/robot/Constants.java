// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.generated.TunerConstants;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. On a computer it is "sim" (physics sim), or "replay" (log replay from a file) when
 * the ROBOT_SIM_MODE environment variable is REPLAY.
 */
public final class Constants {
  /** Environment variable that picks the desktop mode: unset or SIM, or REPLAY. */
  public static final String SIM_MODE_ENV_VAR = "ROBOT_SIM_MODE";

  public static final Mode simMode = simModeFromEnvironment();
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  /** The bus every drivetrain device lives on. Change the bus name in TunerConstants. */
  public static final CANBus CAN_BUS = TunerConstants.kCANBus;

  /**
   * Enables Field Oriented Control on every Phoenix control request. Needs a Phoenix Pro license;
   * turn it on once the motors are licensed.
   */
  public static final boolean USE_FOC = false;

  /** High-frequency odometry rate. CAN FD (CANivore) can carry 250 Hz; the roboRIO bus 100 Hz. */
  public static final double ODOMETRY_HZ = CAN_BUS.isNetworkFD() ? 250.0 : 100.0;

  /** Rate for signals the drive code reacts to: velocities, applied volts, absolute encoders. */
  public static final double CONTROL_SIGNAL_HZ = 50.0;

  /** Rate for signals only used to watch the robot's health, like motor currents. */
  public static final double HEALTH_SIGNAL_HZ = 10.0;

  /** False while no gyro is fitted: heading then comes from the wheel encoders alone. */
  public static final boolean HAS_GYRO = false;

  private static Mode simModeFromEnvironment() {
    return "REPLAY".equalsIgnoreCase(System.getenv(SIM_MODE_ENV_VAR)) ? Mode.REPLAY : Mode.SIM;
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
