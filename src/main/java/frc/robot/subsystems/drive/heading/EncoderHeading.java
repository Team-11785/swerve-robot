package frc.robot.subsystems.drive.heading;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;

/** Heading worked out only from how the wheels moved. Needs no gyro, but drifts over time. */
public class EncoderHeading implements HeadingSource {
  private Rotation2d heading = Rotation2d.kZero;

  @Override
  public Rotation2d headingAt(int sampleIndex, Twist2d wheelTwist) {
    heading = heading.plus(new Rotation2d(wheelTwist.dtheta));
    return heading;
  }
}
