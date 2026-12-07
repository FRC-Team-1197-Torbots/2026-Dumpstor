package frc.robot.power;

import com.ctre.phoenix6.BaseStatusSignal;
import java.util.List;

/**
 * Hardware-agnostic motor telemetry and current-limit scaling adapter.
 * Implementing this interface allows non-CTRE motor controllers (e.g. REV or WPILib
 * ExpansionHub motors) to participate in {@link PowerManager} diagnostics and load shedding.
 */
public interface MotorPowerSource {
    String subsystemName();

    String motorName();

    String busName();

    PowerPriority priority();

    double baseSupplyLimitAmps();

    double baseStatorLimitAmps();

    boolean supportsDynamicCurrentScaling();

    /** Optional Phoenix 6 signals to batch-refresh via {@link BaseStatusSignal#refreshAll}. */
    default List<BaseStatusSignal> statusSignals() {
        return List.of();
    }

    /** Samples current motor telemetry (called after signals have been refreshed). */
    RawMotorReading sample();

    /**
     * Applies a dynamic current-limit scale factor in [0.0, 1.0].
     * Implementations should avoid blocking the 50 Hz main robot loop.
     */
    default void applyCurrentLimitScale(double scale) {}

    /** Raw measurements read from a motor controller before derived stall/energy processing. */
    record RawMotorReading(
        double supplyCurrentAmps,
        double statorCurrentAmps,
        double appliedVoltageV,
        double supplyVoltageV,
        double velocityRPS,
        double positionRots,
        double tempCelsius,
        boolean connected
    ) {}
}
