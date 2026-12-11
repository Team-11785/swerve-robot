package frc.robot.subsystems.drive.heading;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class FallbackHeadingTest {
  private static final double EPSILON = 1e-9;
  private static final Twist2d NO_MOTION = new Twist2d();

  private FakeHeading primary;
  private FakeHeading backup;
  private FallbackHeading fallback;

  @BeforeEach
  void setUp() {
    primary = new FakeHeading();
    backup = new FakeHeading();
    fallback = new FallbackHeading(primary, backup);
  }

  @Test
  void usesBackupWhilePrimaryIsDisconnected() {
    primary.connected = false;
    backup.heading = Rotation2d.fromDegrees(30);

    assertEquals(30.0, degreesNow(), EPSILON);
    assertFalse(fallback.isUsingPrimary());
  }

  @Test
  void switchingToPrimaryDoesNotJump() {
    primary.connected = false;
    backup.heading = Rotation2d.fromDegrees(30);
    degreesNow();

    primary.connected = true;
    primary.heading = Rotation2d.fromDegrees(100);

    assertEquals(30.0, degreesNow(), EPSILON);
    assertTrue(fallback.isUsingPrimary());
  }

  @Test
  void followsPrimaryAfterSwitching() {
    primary.connected = false;
    backup.heading = Rotation2d.fromDegrees(30);
    degreesNow();
    primary.connected = true;
    primary.heading = Rotation2d.fromDegrees(100);
    degreesNow();

    primary.heading = Rotation2d.fromDegrees(110);

    assertEquals(40.0, degreesNow(), EPSILON);
  }

  @Test
  void losingPrimaryMidTurnDoesNotJump() {
    primary.heading = Rotation2d.fromDegrees(50);
    backup.heading = Rotation2d.fromDegrees(45);
    double beforeDisconnect = degreesNow();

    primary.connected = false;

    assertEquals(beforeDisconnect, degreesNow(), EPSILON);
  }

  @Test
  void reconnectingReSeedsWithoutJumping() {
    primary.heading = Rotation2d.fromDegrees(10);
    degreesNow();
    primary.connected = false;
    backup.heading = Rotation2d.fromDegrees(80);
    double whileDisconnected = degreesNow();

    primary.connected = true;
    primary.heading = Rotation2d.fromDegrees(-120);

    assertEquals(whileDisconnected, degreesNow(), EPSILON);
  }

  private double degreesNow() {
    return fallback.headingAt(0, NO_MOTION).getDegrees();
  }
}
