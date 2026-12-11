package frc.robot.input;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/** Turns raw stick values into driver commands: deadband first, then squared for fine control. */
public final class JoystickShaping {
  private JoystickShaping() {}

  /**
   * Shapes a two-axis stick. The deadband is round, so diagonals feel the same as straight pushes.
   *
   * @return a vector with length 0 to 1, pointing where the stick points
   */
  public static Translation2d shapeTranslation(double forward, double left, double deadband) {
    double length = MathUtil.applyDeadband(Math.hypot(forward, left), deadband);
    if (length == 0.0) {
      return Translation2d.kZero;
    }
    return new Translation2d(length * length, new Rotation2d(forward, left));
  }

  /** Shapes a one-axis stick, keeping its sign. */
  public static double shapeAxis(double value, double deadband) {
    double shaped = MathUtil.applyDeadband(value, deadband);
    return Math.copySign(shaped * shaped, shaped);
  }
}
