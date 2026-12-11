// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.auto.PathPlannerSetup;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.DriveSysId;
import frc.robot.commands.JoystickDrive;
import frc.robot.commands.ResetHeading;
import frc.robot.di.DriveContainer;
import frc.robot.di.RealHardware;
import frc.robot.di.ReplayHardware;
import frc.robot.di.RobotHardware;
import frc.robot.di.SimHardware;
import frc.robot.hardware.phoenix.PhoenixConfig;
import frc.robot.hardware.phoenix.PhoenixContext;
import frc.robot.hardware.phoenix.PhoenixOdometryThread;
import frc.robot.hardware.phoenix.PhoenixSignals;
import frc.robot.subsystems.drive.Drive;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * The composition root: the one place the robot is assembled. It picks the hardware for the current
 * mode, builds the subsystems from it, and binds the controller.
 */
public class RobotContainer {
  private static final int DRIVER_CONTROLLER_PORT = 0;

  private final PhoenixSignals phoenixSignals = new PhoenixSignals();
  private final Lock odometryLock = new ReentrantLock();
  private final CommandXboxController controller =
      new CommandXboxController(DRIVER_CONTROLLER_PORT);
  private final Drive drive;
  private final LoggedDashboardChooser<Command> autoChooser;

  public RobotContainer() {
    RobotHardware hardware = createHardware(Constants.currentMode);
    DriveContainer driveContainer = new DriveContainer(hardware, odometryLock, Constants.HAS_GYRO);
    drive = driveContainer.getDrive();

    PathPlannerSetup.configure(drive, driveContainer.getConfig());
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    addCharacterizationOptions(new DriveSysId(drive));
    configureButtonBindings();
  }

  /** Refreshes every Phoenix signal in one CAN call. Robot runs this before the scheduler. */
  public void refreshSensors() {
    phoenixSignals.refreshAll();
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  private RobotHardware createHardware(Constants.Mode mode) {
    return switch (mode) {
      case REAL -> new RealHardware(createPhoenixContext());
      case SIM -> new SimHardware();
      case REPLAY -> new ReplayHardware();
    };
  }

  private PhoenixContext createPhoenixContext() {
    PhoenixConfig config =
        new PhoenixConfig(
            Constants.CAN_BUS,
            Constants.USE_FOC,
            Constants.ODOMETRY_HZ,
            Constants.CONTROL_SIGNAL_HZ,
            Constants.HEALTH_SIGNAL_HZ);
    return new PhoenixContext(
        config, new PhoenixOdometryThread(config, odometryLock), phoenixSignals);
  }

  private void addCharacterizationOptions(DriveSysId sysId) {
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)", sysId.quasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)", sysId.quasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", sysId.dynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", sysId.dynamic(SysIdRoutine.Direction.kReverse));
  }

  private void configureButtonBindings() {
    drive.setDefaultCommand(new JoystickDrive(drive, controller));

    // Lock to 0° while A is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.kZero));

    // X pattern when X is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Re-zero field forward when B is pressed
    controller.b().onTrue(new ResetHeading(drive));
  }
}
