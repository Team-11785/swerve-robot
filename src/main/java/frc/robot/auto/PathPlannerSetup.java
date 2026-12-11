package frc.robot.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.util.AllianceFlip;
import frc.robot.util.LocalADStarAK;
import org.littletonrobotics.junction.Logger;

/** Connects PathPlanner to the drive. PathPlanner's API needs method references, kept here. */
public final class PathPlannerSetup {
  private static final double ROBOT_MASS_KG = 74.088;
  private static final double ROBOT_MOI = 6.883;
  private static final double WHEEL_COF = 1.2;
  private static final double TRANSLATION_KP = 5.0;
  private static final double ROTATION_KP = 5.0;

  private PathPlannerSetup() {}

  public static void configure(Drive drive, DriveConfig driveConfig) {
    AutoBuilder.configure(
        drive::getPose,
        drive::setPose,
        drive::getChassisSpeeds,
        drive::runVelocity,
        new PPHolonomicDriveController(
            new PIDConstants(TRANSLATION_KP, 0.0, 0.0), new PIDConstants(ROTATION_KP, 0.0, 0.0)),
        robotConfig(driveConfig),
        AllianceFlip::isRedAlliance,
        drive);
    Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) ->
            Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0])));
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose));
  }

  private static RobotConfig robotConfig(DriveConfig driveConfig) {
    return new RobotConfig(
        ROBOT_MASS_KG,
        ROBOT_MOI,
        new ModuleConfig(
            driveConfig.wheelRadiusMeters(),
            driveConfig.maxLinearSpeedMetersPerSec(),
            WHEEL_COF,
            DCMotor.getKrakenX60Foc(1).withReduction(driveConfig.driveGearRatio()),
            driveConfig.slipCurrentAmps(),
            1),
        driveConfig.moduleTranslations());
  }
}
