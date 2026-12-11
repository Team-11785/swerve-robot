package frc.robot.subsystems.drive.heading;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;

/**
 * Uses the primary source while it is connected and the backup otherwise. Both are updated every
 * sample, and switching re-seeds the new source so the heading never jumps.
 */
public class FallbackHeading implements HeadingSource {
  private final HeadingSource primary;
  private final HeadingSource backup;
  private boolean usingPrimary = false;
  private Rotation2d offset = Rotation2d.kZero;
  private Rotation2d lastHeading = Rotation2d.kZero;

  public FallbackHeading(HeadingSource primary, HeadingSource backup) {
    this.primary = primary;
    this.backup = backup;
  }

  @Override
  public void periodic() {
    primary.periodic();
    backup.periodic();
  }

  @Override
  public Rotation2d headingAt(int sampleIndex, Twist2d wheelTwist) {
    Rotation2d primaryHeading = primary.headingAt(sampleIndex, wheelTwist);
    Rotation2d backupHeading = backup.headingAt(sampleIndex, wheelTwist);
    boolean primaryConnected = primary.isConnected();
    Rotation2d activeHeading = primaryConnected ? primaryHeading : backupHeading;

    if (primaryConnected != usingPrimary) {
      offset = lastHeading.minus(activeHeading);
      usingPrimary = primaryConnected;
    }
    lastHeading = activeHeading.plus(offset);
    return lastHeading;
  }

  /** True while the primary source is the one being used. */
  public boolean isUsingPrimary() {
    return usingPrimary;
  }
}
