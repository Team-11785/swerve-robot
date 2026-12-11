package frc.robot.subsystems.drive.odometry;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.subsystems.drive.heading.HeadingSource;

/**
 * Tracks where the robot is on the field from wheel samples and a heading source. Plain math with
 * no hardware, so it can be unit tested.
 */
public class SwerveOdometry {
  private final SwerveDriveKinematics kinematics;
  private final HeadingSource headingSource;
  private final SwerveDrivePoseEstimator poseEstimator;
  private SwerveModulePosition[] lastPositions;
  private Rotation2d rawHeading = Rotation2d.kZero;

  public SwerveOdometry(SwerveDriveKinematics kinematics, HeadingSource headingSource) {
    this.kinematics = kinematics;
    this.headingSource = headingSource;
    this.lastPositions = zeroPositions(kinematics.getModules().length);
    this.poseEstimator =
        new SwerveDrivePoseEstimator(kinematics, rawHeading, lastPositions, Pose2d.kZero);
  }

  /** Adds one odometry sample: every module's position at the same moment. */
  public void addSample(
      double timestampSeconds, int sampleIndex, SwerveModulePosition[] positions) {
    Twist2d wheelTwist = kinematics.toTwist2d(lastPositions, positions);
    lastPositions = positions;
    rawHeading = headingSource.headingAt(sampleIndex, wheelTwist);
    poseEstimator.updateWithTime(timestampSeconds, rawHeading, positions);
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Moves the robot to a new pose. Re-zeroing the heading is a reset with a new rotation. */
  public void resetPose(Pose2d pose, SwerveModulePosition[] positions) {
    lastPositions = positions;
    poseEstimator.resetPosition(rawHeading, positions, pose);
  }

  public void addVisionMeasurement(
      Pose2d visionPose, double timestampSeconds, Matrix<N3, N1> standardDeviations) {
    poseEstimator.addVisionMeasurement(visionPose, timestampSeconds, standardDeviations);
  }

  private static SwerveModulePosition[] zeroPositions(int moduleCount) {
    SwerveModulePosition[] positions = new SwerveModulePosition[moduleCount];
    for (int i = 0; i < moduleCount; i++) {
      positions[i] = new SwerveModulePosition();
    }
    return positions;
  }
}
