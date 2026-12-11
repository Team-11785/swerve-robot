package frc.robot.subsystems.drive.odometry;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.robot.subsystems.drive.heading.EncoderHeading;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class SwerveOdometryTest {
  private static final double HALF_TRACK_METERS = 0.25;
  private static final double SAMPLE_PERIOD_SECS = 0.01;
  private static final double POSITION_EPSILON = 1e-3;
  private static final double ANGLE_EPSILON_DEGREES = 0.1;
  private static final Translation2d[] MODULE_TRANSLATIONS = {
    new Translation2d(HALF_TRACK_METERS, HALF_TRACK_METERS),
    new Translation2d(HALF_TRACK_METERS, -HALF_TRACK_METERS),
    new Translation2d(-HALF_TRACK_METERS, HALF_TRACK_METERS),
    new Translation2d(-HALF_TRACK_METERS, -HALF_TRACK_METERS)
  };

  private SwerveOdometry odometry;

  @BeforeEach
  void setUp() {
    odometry =
        new SwerveOdometry(new SwerveDriveKinematics(MODULE_TRANSLATIONS), new EncoderHeading());
  }

  @Test
  void drivingStraightMovesForward() {
    for (int step = 1; step <= 100; step++) {
      odometry.addSample(step * SAMPLE_PERIOD_SECS, 0, allWheelsPointing(0.0, step * 0.01));
    }

    Pose2d pose = odometry.getPose();
    assertEquals(1.0, pose.getX(), POSITION_EPSILON);
    assertEquals(0.0, pose.getY(), POSITION_EPSILON);
    assertEquals(0.0, pose.getRotation().getDegrees(), ANGLE_EPSILON_DEGREES);
  }

  @Test
  void spinningInPlaceTurnsWithEncoderHeading() {
    double radiusMeters = MODULE_TRANSLATIONS[0].getNorm();
    double quarterTurnRad = Math.PI / 2;
    int steps = 90;
    for (int step = 1; step <= steps; step++) {
      double wheelDistance = radiusMeters * quarterTurnRad * step / steps;
      odometry.addSample(step * SAMPLE_PERIOD_SECS, 0, spinningWheels(wheelDistance));
    }

    assertEquals(90.0, odometry.getPose().getRotation().getDegrees(), ANGLE_EPSILON_DEGREES);
  }

  @Test
  void resetPoseReZeroesHeading() {
    odometry.addSample(SAMPLE_PERIOD_SECS, 0, spinningWheels(0.2));
    SwerveModulePosition[] current = spinningWheels(0.2);

    odometry.resetPose(new Pose2d(1.0, 2.0, Rotation2d.kZero), current);

    assertEquals(0.0, odometry.getPose().getRotation().getDegrees(), ANGLE_EPSILON_DEGREES);
    assertEquals(1.0, odometry.getPose().getX(), POSITION_EPSILON);
  }

  private static SwerveModulePosition[] allWheelsPointing(double degrees, double distanceMeters) {
    SwerveModulePosition[] positions = new SwerveModulePosition[MODULE_TRANSLATIONS.length];
    for (int i = 0; i < positions.length; i++) {
      positions[i] = new SwerveModulePosition(distanceMeters, Rotation2d.fromDegrees(degrees));
    }
    return positions;
  }

  /** Every wheel turned 90° from its corner direction, so the robot spins counter-clockwise. */
  private static SwerveModulePosition[] spinningWheels(double distanceMeters) {
    SwerveModulePosition[] positions = new SwerveModulePosition[MODULE_TRANSLATIONS.length];
    for (int i = 0; i < positions.length; i++) {
      Rotation2d tangent = MODULE_TRANSLATIONS[i].getAngle().plus(Rotation2d.kCCW_90deg);
      positions[i] = new SwerveModulePosition(distanceMeters, tangent);
    }
    return positions;
  }
}
