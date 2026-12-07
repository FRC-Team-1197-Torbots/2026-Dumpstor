package frc.robot.power;

/**
 * Immutable per-tick telemetry sample for a single monitored motor.
 */
public record MotorPowerSample(
    String subsystemName,
    String motorName,
    PowerPriority priority,
    double supplyCurrentAmps,
    double statorCurrentAmps,
    double appliedVoltageV,
    double supplyVoltageV,
    double velocityRPS,
    double positionRots,
    double tempCelsius,
    double currentScaleApplied,
    boolean connected,
    boolean stalled
) {
    public double electricalPowerWatts() {
        return Math.abs(supplyCurrentAmps) * Math.max(0.0, supplyVoltageV);
    }

    public double mechanicalPowerProxyWatts() {
        return Math.abs(statorCurrentAmps * appliedVoltageV);
    }
}
