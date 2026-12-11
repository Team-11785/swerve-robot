// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.hardware.phoenix.PhoenixContext;
import java.util.Queue;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon;
  private final StatusSignal<Angle> yaw;
  private final Queue<Double> yawPositionQueue;
  private final Queue<Double> yawTimestampQueue;
  private final StatusSignal<AngularVelocity> yawVelocity;

  /**
   * @param pigeonConfigs applied to the Pigeon on startup, or null to use factory defaults
   */
  public GyroIOPigeon2(int pigeonId, Pigeon2Configuration pigeonConfigs, PhoenixContext phoenix) {
    pigeon = new Pigeon2(pigeonId, phoenix.config().canBus());
    yaw = pigeon.getYaw();
    yawVelocity = pigeon.getAngularVelocityZWorld();
    pigeon
        .getConfigurator()
        .apply(pigeonConfigs != null ? pigeonConfigs : new Pigeon2Configuration());

    pigeon.getConfigurator().setYaw(0.0);
    yaw.setUpdateFrequency(phoenix.config().odometryHz());
    yawVelocity.setUpdateFrequency(50.0);
    pigeon.optimizeBusUtilization();
    phoenix.signals().register(yaw, yawVelocity);
    yawTimestampQueue = phoenix.odometryThread().makeTimestampQueue();
    yawPositionQueue = phoenix.odometryThread().registerSignal(yaw.clone());
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = BaseStatusSignal.isAllGood(yaw, yawVelocity);
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
