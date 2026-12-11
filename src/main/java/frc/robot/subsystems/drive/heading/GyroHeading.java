package frc.robot.subsystems.drive.heading;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.subsystems.drive.io.GyroIO;
import frc.robot.subsystems.drive.io.GyroIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;

/** Heading read from a gyro. Holds its last value while the gyro is disconnected. */
public class GyroHeading implements HeadingSource {
  private final GyroIO io;
  private final GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();
  private final Alert disconnectedAlert = new Alert("Gyro disconnected.", AlertType.kError);
  private Rotation2d lastHeading = Rotation2d.kZero;

  public GyroHeading(GyroIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Gyro", inputs);
    disconnectedAlert.set(!inputs.connected);
  }

  @Override
  public Rotation2d headingAt(int sampleIndex, Twist2d wheelTwist) {
    if (inputs.connected) {
      lastHeading = sampleOrLatest(sampleIndex);
    }
    return lastHeading;
  }

  @Override
  public boolean isConnected() {
    return inputs.connected;
  }

  /** The gyro may have fewer samples than the wheels this loop; fall back to its newest value. */
  private Rotation2d sampleOrLatest(int sampleIndex) {
    Rotation2d[] samples = inputs.odometryYawPositions;
    if (samples.length == 0) {
      return inputs.yawPosition;
    }
    return samples[Math.min(sampleIndex, samples.length - 1)];
  }
}
