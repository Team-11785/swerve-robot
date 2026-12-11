package frc.robot.input;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class JoystickShapingTest {
  private static final double DEADBAND = 0.1;
  private static final double EPSILON = 1e-9;

  @Test
  void stickInsideDeadbandGivesNoMotion() {
    Translation2d shaped = JoystickShaping.shapeTranslation(0.05, 0.05, DEADBAND);
    assertEquals(0.0, shaped.getNorm(), EPSILON);
  }

  @Test
  void fullStickGivesFullSpeed() {
    Translation2d shaped = JoystickShaping.shapeTranslation(1.0, 0.0, DEADBAND);
    assertEquals(1.0, shaped.getX(), EPSILON);
    assertEquals(0.0, shaped.getY(), EPSILON);
  }

  @Test
  void diagonalKeepsItsDirection() {
    Translation2d shaped = JoystickShaping.shapeTranslation(0.6, 0.6, DEADBAND);
    assertEquals(45.0, shaped.getAngle().getDegrees(), EPSILON);
  }

  @Test
  void halfStickIsSquaredAfterDeadband() {
    double afterDeadband = (0.55 - DEADBAND) / (1.0 - DEADBAND);
    Translation2d shaped = JoystickShaping.shapeTranslation(0.55, 0.0, DEADBAND);
    assertEquals(afterDeadband * afterDeadband, shaped.getX(), EPSILON);
  }

  @Test
  void axisKeepsItsSign() {
    assertEquals(-1.0, JoystickShaping.shapeAxis(-1.0, DEADBAND), EPSILON);
    assertEquals(0.0, JoystickShaping.shapeAxis(-0.05, DEADBAND), EPSILON);
  }
}
