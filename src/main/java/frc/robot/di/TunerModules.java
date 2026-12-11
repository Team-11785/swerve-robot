package frc.robot.di;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.ModuleCorner;

/**
 * The only place that reads the Tuner X generated file. Regenerating TunerConstants can't leak into
 * the rest of the code past here.
 */
final class TunerModules {
  private TunerModules() {}

  static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      constantsFor(ModuleCorner corner) {
    return switch (corner) {
      case FRONT_LEFT -> TunerConstants.FrontLeft;
      case FRONT_RIGHT -> TunerConstants.FrontRight;
      case BACK_LEFT -> TunerConstants.BackLeft;
      case BACK_RIGHT -> TunerConstants.BackRight;
    };
  }

  static DriveConfig driveConfig() {
    var frontLeft = constantsFor(ModuleCorner.FRONT_LEFT);
    return new DriveConfig(
        moduleTranslations(),
        frontLeft.WheelRadius,
        frontLeft.DriveMotorGearRatio,
        frontLeft.SlipCurrent,
        TunerConstants.kSpeedAt12Volts.in(MetersPerSecond));
  }

  static int pigeonId() {
    return TunerConstants.DrivetrainConstants.Pigeon2Id;
  }

  private static Translation2d[] moduleTranslations() {
    ModuleCorner[] corners = ModuleCorner.values();
    Translation2d[] translations = new Translation2d[corners.length];
    for (int i = 0; i < corners.length; i++) {
      var constants = constantsFor(corners[i]);
      translations[i] = new Translation2d(constants.LocationX, constants.LocationY);
    }
    return translations;
  }
}
