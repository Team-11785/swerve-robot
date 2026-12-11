package frc.robot.di;

import frc.robot.subsystems.drive.ModuleCorner;
import frc.robot.subsystems.drive.io.GyroIO;
import frc.robot.subsystems.drive.io.GyroIONone;
import frc.robot.subsystems.drive.io.ModuleIO;
import frc.robot.subsystems.drive.io.ModuleIOSim;

/** Physics simulation of the modules. There is no gyro model, so heading comes from the wheels. */
public class SimHardware implements RobotHardware {
  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return new ModuleIOSim(TunerModules.constantsFor(corner));
  }

  @Override
  public GyroIO createGyroIO() {
    return new GyroIONone();
  }
}
