package frc.robot.hardware.phoenix;

import com.ctre.phoenix6.CANBus;

/**
 * How the Phoenix devices are set up: which bus, whether FOC is on, and how often each kind of
 * signal is sent.
 */
public record PhoenixConfig(
    CANBus canBus,
    boolean useFoc,
    double odometryHz,
    double controlSignalHz,
    double healthSignalHz) {}
