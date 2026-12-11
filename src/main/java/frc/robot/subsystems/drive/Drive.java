// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.drive.heading.HeadingSource;
import frc.robot.subsystems.drive.odometry.SwerveOdometry;
import java.util.concurrent.locks.Lock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * The swerve drive. Commands talk to this class only; it hides the four modules, the heading source
 * and the odometry behind it.
 */
public class Drive extends SubsystemBase {
  private static final double LOOP_PERIOD_SECS = 0.02;

  private final Module[] modules;
  private final HeadingSource headingSource;
  private final SwerveOdometry odometry;
  private final SwerveDriveKinematics kinematics;
  private final DriveConfig config;
  private final Lock odometryLock;

  /**
   * @param modules in {@link ModuleCorner} order
   * @param odometryLock the same lock the odometry thread writes samples under
   */
  public Drive(
      Module[] modules,
      HeadingSource headingSource,
      SwerveOdometry odometry,
      SwerveDriveKinematics kinematics,
      DriveConfig config,
      Lock odometryLock) {
    this.modules = modules;
    this.headingSource = headingSource;
    this.odometry = odometry;
    this.kinematics = kinematics;
    this.config = config;
    this.odometryLock = odometryLock;
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);
  }

  @Override
  public void periodic() {
    readInputs();
    if (DriverStation.isDisabled()) {
      stopModules();
    }
    updateOdometry();
  }

  /**
   * Runs the drive at the desired robot-relative velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, LOOP_PERIOD_SECS);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(
        setpointStates, config.maxLinearSpeedMetersPerSec());

    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);
    for (int i = 0; i < modules.length; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (Module module : modules) {
      module.runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[modules.length];
    for (int i = 0; i < modules.length; i++) {
      headings[i] = config.moduleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return odometry.getPose();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    odometry.resetPose(pose, getModulePositions());
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    odometry.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  public double getMaxLinearSpeedMetersPerSec() {
    return config.maxLinearSpeedMetersPerSec();
  }

  public double getMaxAngularSpeedRadPerSec() {
    return config.maxAngularSpeedRadPerSec();
  }

  public double getDriveBaseRadiusMeters() {
    return config.driveBaseRadiusMeters();
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[modules.length];
    for (int i = 0; i < modules.length; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double total = 0.0;
    for (Module module : modules) {
      total += module.getFFCharacterizationVelocity();
    }
    return total / modules.length;
  }

  /** Reads every sensor while the odometry thread is paused, so all samples line up. */
  private void readInputs() {
    odometryLock.lock();
    try {
      headingSource.periodic();
      for (Module module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }
  }

  private void stopModules() {
    for (Module module : modules) {
      module.stop();
    }
    Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
    Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
  }

  /** Feeds every odometry sample from this loop into the pose estimate. */
  private void updateOdometry() {
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    for (int sample = 0; sample < sampleTimestamps.length; sample++) {
      odometry.addSample(sampleTimestamps[sample], sample, getOdometryPositions(sample));
    }
  }

  private SwerveModulePosition[] getOdometryPositions(int sample) {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getOdometryPositions()[sample];
    }
    return positions;
  }

  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }
}
