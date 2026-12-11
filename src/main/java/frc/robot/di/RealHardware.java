package frc.robot.di;

import frc.robot.hardware.phoenix.PhoenixContext;
import frc.robot.subsystems.drive.ModuleCorner;
import frc.robot.subsystems.drive.io.GyroIO;
import frc.robot.subsystems.drive.io.GyroIOPigeon2;
import frc.robot.subsystems.drive.io.ModuleIO;
import frc.robot.subsystems.drive.io.ModuleIOTalonFX;

/** The real robot: Kraken drive and steer motors with CANcoders, and a Pigeon 2 when fitted. */
public class RealHardware implements RobotHardware {
  private final PhoenixContext phoenix;

  public RealHardware(PhoenixContext phoenix) {
    this.phoenix = phoenix;
  }

  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return new ModuleIOTalonFX(TunerModules.constantsFor(corner), phoenix);
  }

  @Override
  public GyroIO createGyroIO() {
    return new GyroIOPigeon2(TunerModules.pigeonId(), null, phoenix);
  }

  @Override
  public void start() {
    phoenix.odometryThread().start();
  }
}
