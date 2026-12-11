package frc.robot.di;

import frc.robot.subsystems.drive.ModuleCorner;
import frc.robot.subsystems.drive.io.GyroIO;
import frc.robot.subsystems.drive.io.ModuleIO;

/**
 * Creates the IO objects for one way of running the robot: real hardware, physics sim, or log
 * replay. Everything above the IO layer is built the same way for all three.
 */
public interface RobotHardware {
  ModuleIO createModuleIO(ModuleCorner corner);

  GyroIO createGyroIO();

  /** Starts background work (like the odometry thread) once every IO object exists. */
  default void start() {}
}
