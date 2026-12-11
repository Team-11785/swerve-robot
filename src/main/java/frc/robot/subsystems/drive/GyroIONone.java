package frc.robot.subsystems.drive;

/**
 * Used when the robot has no gyro. It always reports "not connected", so Drive works out the
 * heading from how the wheels moved (encoder heading).
 */
public class GyroIONone implements GyroIO {}
