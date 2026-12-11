package frc.robot.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

/** SysId tests for the drive motors. Each test first settles the modules straight for a second. */
public class DriveSysId {
  private static final double SETTLE_SECS = 1.0;

  private final Drive drive;
  private final SysIdRoutine routine;

  public DriveSysId(Drive drive) {
    this.drive = drive;
    this.routine =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> drive.runCharacterization(voltage.in(Volts)), null, drive));
  }

  public Command quasistatic(SysIdRoutine.Direction direction) {
    return settleModules().andThen(routine.quasistatic(direction));
  }

  public Command dynamic(SysIdRoutine.Direction direction) {
    return settleModules().andThen(routine.dynamic(direction));
  }

  private Command settleModules() {
    return drive.run(() -> drive.runCharacterization(0.0)).withTimeout(SETTLE_SECS);
  }
}
