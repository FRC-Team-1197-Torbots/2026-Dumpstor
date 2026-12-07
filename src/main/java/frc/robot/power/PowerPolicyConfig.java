package frc.robot.power;

import java.util.List;
import org.wpilib.hardware.bus.CANPort;

/**
 * Portable configuration for {@link PowerManager} and {@link BatteryEstimator}.
 * Zero robot-specific constants are referenced here so the {@code frc.robot.power}
 * package can be copied straight into future 2027+ robot projects.
 */
public record PowerPolicyConfig(
    double nominalBatteryVoltageV,
    double brownoutVoltageV,
    double recoveryVoltageV,
    boolean applyBrownoutVoltagesToController,
    double warningVoltageV,
    double criticalVoltageV,
    double emergencyVoltageV,
    double totalSupplyBudgetAmps,
    double criticalSupplyBudgetAmps,
    double quiescentCurrentAmps,
    double initialRIntOhms,
    double rIntWarnOhms,
    double rIntPoorOhms,
    double stallCurrentAmps,
    double stallVelocityRPS,
    double stallMinVoltageV,
    double stallDurationSeconds,
    double thermalWarnCelsius,
    double canUtilizationWarnRatio,
    double minShedHoldSeconds,
    double dynamicLimitApplyPeriodSeconds,
    boolean enableActiveLoadShedding,
    boolean enableDataLog,
    boolean enableSignalLogger,
    boolean enableTelemetryPublishing,
    List<CANPort> monitoredCanPorts
) {
    /** Returns conservative competition defaults for WPILib 2027 SystemCore robots. */
    public static PowerPolicyConfig defaults() {
        return new PowerPolicyConfig(
            12.6,
            6.8,
            7.5,
            false,
            10.5,
            9.2,
            8.0,
            180.0,
            235.0,
            3.0,
            0.018,
            0.028,
            0.038,
            22.0,
            0.5,
            1.5,
            0.35,
            68.0,
            0.75,
            1.0,
            0.25,
            true,
            true,
            true,
            true,
            List.of(CANPort.CAN_S0, CANPort.CAN_S1, CANPort.CAN_S4)
        );
    }

    public PowerPolicyConfig withMonitoredCanPorts(List<CANPort> ports) {
        return new PowerPolicyConfig(
            nominalBatteryVoltageV,
            brownoutVoltageV,
            recoveryVoltageV,
            applyBrownoutVoltagesToController,
            warningVoltageV,
            criticalVoltageV,
            emergencyVoltageV,
            totalSupplyBudgetAmps,
            criticalSupplyBudgetAmps,
            quiescentCurrentAmps,
            initialRIntOhms,
            rIntWarnOhms,
            rIntPoorOhms,
            stallCurrentAmps,
            stallVelocityRPS,
            stallMinVoltageV,
            stallDurationSeconds,
            thermalWarnCelsius,
            canUtilizationWarnRatio,
            minShedHoldSeconds,
            dynamicLimitApplyPeriodSeconds,
            enableActiveLoadShedding,
            enableDataLog,
            enableSignalLogger,
            enableTelemetryPublishing,
            List.copyOf(ports)
        );
    }

    public PowerPolicyConfig withActiveLoadShedding(boolean enabled) {
        return new PowerPolicyConfig(
            nominalBatteryVoltageV,
            brownoutVoltageV,
            recoveryVoltageV,
            applyBrownoutVoltagesToController,
            warningVoltageV,
            criticalVoltageV,
            emergencyVoltageV,
            totalSupplyBudgetAmps,
            criticalSupplyBudgetAmps,
            quiescentCurrentAmps,
            initialRIntOhms,
            rIntWarnOhms,
            rIntPoorOhms,
            stallCurrentAmps,
            stallVelocityRPS,
            stallMinVoltageV,
            stallDurationSeconds,
            thermalWarnCelsius,
            canUtilizationWarnRatio,
            minShedHoldSeconds,
            dynamicLimitApplyPeriodSeconds,
            enabled,
            enableDataLog,
            enableSignalLogger,
            enableTelemetryPublishing,
            monitoredCanPorts
        );
    }

    public PowerPolicyConfig withBrownoutVoltages(
        double newBrownoutV,
        double newRecoveryV,
        boolean applyToController
    ) {
        return new PowerPolicyConfig(
            nominalBatteryVoltageV,
            newBrownoutV,
            newRecoveryV,
            applyToController,
            warningVoltageV,
            criticalVoltageV,
            emergencyVoltageV,
            totalSupplyBudgetAmps,
            criticalSupplyBudgetAmps,
            quiescentCurrentAmps,
            initialRIntOhms,
            rIntWarnOhms,
            rIntPoorOhms,
            stallCurrentAmps,
            stallVelocityRPS,
            stallMinVoltageV,
            stallDurationSeconds,
            thermalWarnCelsius,
            canUtilizationWarnRatio,
            minShedHoldSeconds,
            dynamicLimitApplyPeriodSeconds,
            enableActiveLoadShedding,
            enableDataLog,
            enableSignalLogger,
            enableTelemetryPublishing,
            monitoredCanPorts
        );
    }
}
