package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlip;

/**
 * Re-zero button: point the robot away from the driver, press it, and that direction becomes field
 * forward. Works while disabled too.
 */
public class ResetHeading extends Command {
  private final Drive drive;

  public ResetHeading(Drive drive) {
    this.drive = drive;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    Rotation2d awayFromDriver =
        AllianceFlip.isRedAlliance() ? Rotation2d.k180deg : Rotation2d.kZero;
    drive.setPose(new Pose2d(drive.getPose().getTranslation(), awayFromDriver));
  }

  @Override
  public boolean isFinished() {
    return true;
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}
