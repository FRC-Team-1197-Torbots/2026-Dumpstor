package frc.robot.power;

import java.util.Map;

/**
 * Immutable snapshot of real-time power, battery, CAN, and AI diagnostics computed on each tick.
 */
public record PowerDiagnosticsSnapshot(
    double timestampSeconds,
    double batteryVoltageV,
    double inputVoltageV,
    double rail3V3VoltageV,
    double rail3V3CurrentA,
    boolean rail3V3Enabled,
    int rail3V3FaultCount,
    double cpuTempCelsius,
    boolean isBrownedOut,
    boolean isSysActive,
    int brownoutEventCount,
    double cumulativeBrownoutSeconds,
    double estimatedMotorSupplyCurrentA,
    double estimatedTotalCurrentA,
    double estimatedTotalPowerWatts,
    double totalEnergyWh,
    double pdpTotalCurrentA,
    double unaccountedCurrentA,
    double openCircuitVoltageV,
    double internalResistanceOhms,
    double voltageSagV,
    double voltageSlopeVps,
    double maxSafeCurrentA,
    double predictedVoltageAt100AV,
    double estimatorConfidence,
    BatteryEstimator.BatteryHealthStatus batteryHealthStatus,
    double brownoutRiskScore,
    double timeToBrownoutSeconds,
    LoadShedTier recommendedShedTier,
    LoadShedTier activeShedTier,
    String topSubsystemName,
    double topSubsystemCurrentA,
    double topSubsystemSharePct,
    String topMotorName,
    double topMotorCurrentA,
    boolean anyStallDetected,
    String stalledMotorsSummary,
    boolean anyDifferentialFightDetected,
    String differentialFightSummary,
    boolean anyThermalWarning,
    Map<String, SubsystemPowerSummary> subsystemSummaries,
    Map<String, CanBusHealth> canBusHealth
) {
    public record SubsystemPowerSummary(
        String subsystemName,
        double supplyCurrentAmps,
        double statorCurrentAmps,
        double powerWatts,
        double energyWh,
        double peakSupplyCurrentAmps,
        int motorCount
    ) {}

    public record CanBusHealth(
        String busName,
        double utilizationPct,
        int busOffCount,
        int txFullCount,
        int receiveErrorCount,
        int transmitErrorCount
    ) {}
}
