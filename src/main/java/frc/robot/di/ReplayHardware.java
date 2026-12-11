package frc.robot.di;

import frc.robot.subsystems.drive.ModuleCorner;
import frc.robot.subsystems.drive.io.GyroIO;
import frc.robot.subsystems.drive.io.GyroIONone;
import frc.robot.subsystems.drive.io.ModuleIO;
import frc.robot.subsystems.drive.io.ModuleIOReplay;

/** Log replay: no hardware at all. AdvantageKit fills every IO's inputs from the log file. */
public class ReplayHardware implements RobotHardware {
  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return new ModuleIOReplay();
  }

  @Override
  public GyroIO createGyroIO() {
    return new GyroIONone();
  }
}
