package frc.robot.di;

import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.Module;
import frc.robot.subsystems.drive.ModuleCorner;
import frc.robot.subsystems.drive.heading.EncoderHeading;
import frc.robot.subsystems.drive.heading.FallbackHeading;
import frc.robot.subsystems.drive.heading.GyroHeading;
import frc.robot.subsystems.drive.heading.HeadingSource;
import frc.robot.subsystems.drive.odometry.SwerveOdometry;
import java.util.concurrent.locks.Lock;

/**
 * Builds the drive and everything it depends on. The graph is the same for real, sim and replay;
 * only the {@link RobotHardware} passed in differs, which is what keeps replay faithful.
 */
public class DriveContainer {
  private final DriveConfig config = TunerModules.driveConfig();
  private final Drive drive;

  /**
   * @param hasGyro false runs on wheel-encoder heading alone; true uses the gyro with an encoder
   *     fallback
   */
  public DriveContainer(RobotHardware hardware, Lock odometryLock, boolean hasGyro) {
    SwerveDriveKinematics kinematics = new SwerveDriveKinematics(config.moduleTranslations());
    Module[] modules = createModules(hardware);
    HeadingSource headingSource = createHeadingSource(hardware, hasGyro);
    SwerveOdometry odometry = new SwerveOdometry(kinematics, headingSource);
    hardware.start();
    drive = new Drive(modules, headingSource, odometry, kinematics, config, odometryLock);
  }

  public Drive getDrive() {
    return drive;
  }

  public DriveConfig getConfig() {
    return config;
  }

  private Module[] createModules(RobotHardware hardware) {
    ModuleCorner[] corners = ModuleCorner.values();
    Module[] modules = new Module[corners.length];
    for (int i = 0; i < corners.length; i++) {
      modules[i] = new Module(hardware.createModuleIO(corners[i]), i, config.wheelRadiusMeters());
    }
    return modules;
  }

  private static HeadingSource createHeadingSource(RobotHardware hardware, boolean hasGyro) {
    if (!hasGyro) {
      return new EncoderHeading();
    }
    return new FallbackHeading(new GyroHeading(hardware.createGyroIO()), new EncoderHeading());
  }
}
