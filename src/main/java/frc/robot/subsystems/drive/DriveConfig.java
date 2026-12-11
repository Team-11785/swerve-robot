package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * The drivetrain's measurements and limits, filled in from TunerConstants by the container.
 *
 * @param moduleTranslations module positions from the robot center, in {@link ModuleCorner} order
 */
public record DriveConfig(
    Translation2d[] moduleTranslations,
    double wheelRadiusMeters,
    double driveGearRatio,
    double slipCurrentAmps,
    double maxLinearSpeedMetersPerSec) {

  /** Distance from the robot center to the farthest module. */
  public double driveBaseRadiusMeters() {
    double radius = 0.0;
    for (Translation2d translation : moduleTranslations) {
      radius = Math.max(radius, translation.getNorm());
    }
    return radius;
  }

  public double maxAngularSpeedRadPerSec() {
    return maxLinearSpeedMetersPerSec / driveBaseRadiusMeters();
  }
}
