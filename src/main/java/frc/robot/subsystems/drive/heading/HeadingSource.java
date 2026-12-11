package frc.robot.subsystems.drive.heading;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;

/**
 * Where the robot's heading comes from: wheel encoders, a gyro, or a gyro with an encoder fallback.
 *
 * <p>Only logged inputs may feed a heading source, so log replay makes the same decisions the robot
 * made.
 */
public interface HeadingSource {
  /** Reads and logs new sensor data. Drive calls this once per loop, before any samples. */
  default void periodic() {}

  /**
   * Returns the raw (not re-zeroed) heading at one odometry sample.
   *
   * @param sampleIndex which of this loop's odometry samples this is, starting at 0
   * @param wheelTwist how the wheels say the robot moved since the previous sample
   */
  Rotation2d headingAt(int sampleIndex, Twist2d wheelTwist);

  /** Whether this source is giving real data right now. */
  default boolean isConnected() {
    return true;
  }
}
