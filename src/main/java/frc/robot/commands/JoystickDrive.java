package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlip;

/**
 * Field-relative driving with an Xbox controller. Left stick moves, right stick turns.
 *
 * <p>Each stick goes through: deadband, square, slew, scale to real speed, field-relative.
 */
public class JoystickDrive extends Command {
  private static final double DEADBAND = 0.1;
  private static final double TRANSLATION_SLEW_PER_SEC = 3.0;
  private static final double ROTATION_SLEW_PER_SEC = 3.0;

  private final Drive drive;
  private final CommandXboxController controller;
  private final SlewRateLimiter forwardLimiter = new SlewRateLimiter(TRANSLATION_SLEW_PER_SEC);
  private final SlewRateLimiter leftLimiter = new SlewRateLimiter(TRANSLATION_SLEW_PER_SEC);
  private final SlewRateLimiter rotationLimiter = new SlewRateLimiter(ROTATION_SLEW_PER_SEC);

  public JoystickDrive(Drive drive, CommandXboxController controller) {
    this.drive = drive;
    this.controller = controller;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    forwardLimiter.reset(0.0);
    leftLimiter.reset(0.0);
    rotationLimiter.reset(0.0);
  }

  @Override
  public void execute() {
    Translation2d translation = readTranslationStick();
    double rotation = readRotationStick();

    double forward = forwardLimiter.calculate(translation.getX());
    double left = leftLimiter.calculate(translation.getY());
    double counterClockwise = rotationLimiter.calculate(rotation);

    ChassisSpeeds fieldSpeeds =
        new ChassisSpeeds(
            forward * drive.getMaxLinearSpeedMetersPerSec(),
            left * drive.getMaxLinearSpeedMetersPerSec(),
            counterClockwise * drive.getMaxAngularSpeedRadPerSec());
    drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, driverForward()));
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /** Left stick as a field direction, with a round deadband and squared length. */
  private Translation2d readTranslationStick() {
    double forward = -controller.getLeftY();
    double left = -controller.getLeftX();
    double length = MathUtil.applyDeadband(Math.hypot(forward, left), DEADBAND);
    if (length == 0.0) {
      return Translation2d.kZero;
    }
    Rotation2d direction = new Rotation2d(forward, left);
    return new Translation2d(length * length, direction);
  }

  /** Right stick X as counter-clockwise turn, with a deadband and squared (sign kept). */
  private double readRotationStick() {
    double counterClockwise = MathUtil.applyDeadband(-controller.getRightX(), DEADBAND);
    return Math.copySign(counterClockwise * counterClockwise, counterClockwise);
  }

  /** The robot heading measured from the driver's "forward", which flips on the red alliance. */
  private Rotation2d driverForward() {
    if (AllianceFlip.isRedAlliance()) {
      return drive.getRotation().plus(Rotation2d.k180deg);
    }
    return drive.getRotation();
  }
}
