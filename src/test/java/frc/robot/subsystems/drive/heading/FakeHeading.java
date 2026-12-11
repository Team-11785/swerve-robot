package frc.robot.subsystems.drive.heading;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;

/** A heading source the test controls directly. */
class FakeHeading implements HeadingSource {
  Rotation2d heading = Rotation2d.kZero;
  boolean connected = true;

  @Override
  public Rotation2d headingAt(int sampleIndex, Twist2d wheelTwist) {
    return heading;
  }

  @Override
  public boolean isConnected() {
    return connected;
  }
}
