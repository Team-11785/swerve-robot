package frc.robot.hardware.phoenix;

/**
 * Everything a Phoenix IO class needs besides its own device IDs, bundled so constructors take one
 * argument instead of three.
 */
public record PhoenixContext(
    PhoenixConfig config, PhoenixOdometryThread odometryThread, PhoenixSignals signals) {}
