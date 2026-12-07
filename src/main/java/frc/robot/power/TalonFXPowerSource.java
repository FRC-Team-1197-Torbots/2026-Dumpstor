package frc.robot.power;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicReference;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * Phoenix 6 {@link TalonFX} adapter for {@link PowerManager}.
 * Caches {@link StatusSignal} handles, sets deterministic CAN update frequencies,
 * and pushes scaled {@link CurrentLimitsConfigs} asynchronously so the 50 Hz loop never blocks.
 */
public class TalonFXPowerSource implements MotorPowerSource {

    private static final double MIN_SCALED_SUPPLY_AMPS = 8.0;
    private static final double MIN_SCALED_STATOR_AMPS = 15.0;
    private static final double CONFIG_APPLY_TIMEOUT_SEC = 0.025;

    private static final ExecutorService CONFIG_EXECUTOR =
        Executors.newSingleThreadExecutor(r -> {
            Thread t = new Thread(r, "PowerManager-TalonConfig");
            t.setDaemon(true);
            return t;
        });

    private final String subsystemName;
    private final String motorName;
    private final TalonFX motor;
    private final PowerPriority priority;
    private final CurrentLimitsConfigs baseLimits;
    private final boolean allowDynamicScaling;

    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Voltage> motorVoltage;
    private final StatusSignal<Voltage> supplyVoltage;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Angle> position;
    private final StatusSignal<Temperature> deviceTemp;
    private final List<BaseStatusSignal> signalList;

    private final AtomicReference<Double> pendingScale = new AtomicReference<>();
    private volatile double lastAppliedScale = 1.0;

    public TalonFXPowerSource(
        String subsystemName,
        String motorName,
        TalonFX motor,
        PowerPriority priority,
        CurrentLimitsConfigs baseLimits,
        boolean allowDynamicScaling
    ) {
        this.subsystemName = subsystemName;
        this.motorName = motorName;
        this.motor = motor;
        this.priority = priority;
        this.baseLimits = baseLimits.clone();
        this.allowDynamicScaling = allowDynamicScaling;

        this.supplyCurrent = motor.getSupplyCurrent();
        this.statorCurrent = motor.getStatorCurrent();
        this.motorVoltage = motor.getMotorVoltage();
        this.supplyVoltage = motor.getSupplyVoltage();
        this.velocity = motor.getVelocity();
        this.position = motor.getPosition();
        this.deviceTemp = motor.getDeviceTemp();
        this.signalList = List.of(
            supplyCurrent,
            statorCurrent,
            motorVoltage,
            supplyVoltage,
            velocity,
            position,
            deviceTemp
        );

        // Ensure high-rate power & stall signals update at 50 Hz while thermal runs at 10 Hz
        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            supplyCurrent,
            statorCurrent,
            motorVoltage,
            velocity,
            position
        );
        BaseStatusSignal.setUpdateFrequencyForAll(10.0, supplyVoltage, deviceTemp);
    }

    @Override
    public String subsystemName() {
        return subsystemName;
    }

    @Override
    public String motorName() {
        return motorName;
    }

    @Override
    public String busName() {
        return motor.getNetwork().getName();
    }

    @Override
    public PowerPriority priority() {
        return priority;
    }

    @Override
    public double baseSupplyLimitAmps() {
        return baseLimits.SupplyCurrentLimit;
    }

    @Override
    public double baseStatorLimitAmps() {
        return baseLimits.StatorCurrentLimit;
    }

    @Override
    public boolean supportsDynamicCurrentScaling() {
        return allowDynamicScaling;
    }

    @Override
    public List<BaseStatusSignal> statusSignals() {
        return signalList;
    }

    @Override
    public RawMotorReading sample() {
        return new RawMotorReading(
            supplyCurrent.getValueAsDouble(),
            statorCurrent.getValueAsDouble(),
            motorVoltage.getValueAsDouble(),
            supplyVoltage.getValueAsDouble(),
            velocity.getValueAsDouble(),
            position.getValueAsDouble(),
            deviceTemp.getValueAsDouble(),
            supplyVoltage.getStatus().isOK() || motor.isConnected()
        );
    }

    @Override
    public void applyCurrentLimitScale(double scale) {
        if (!allowDynamicScaling) {
            return;
        }
        double clampedScale = Math.max(0.0, Math.min(1.0, scale));
        if (Math.abs(clampedScale - lastAppliedScale) < 1e-3) {
            return;
        }
        boolean shouldSchedule = pendingScale.getAndSet(clampedScale) == null;
        if (shouldSchedule) {
            CONFIG_EXECUTOR.submit(this::drainPendingScale);
        }
    }

    private void drainPendingScale() {
        Double target = pendingScale.getAndSet(null);
        if (target == null) {
            return;
        }
        double effectiveScale = target;
        CurrentLimitsConfigs scaled = baseLimits.clone();
        if (effectiveScale <= 0.0) {
            scaled.SupplyCurrentLimit = MIN_SCALED_SUPPLY_AMPS;
            scaled.SupplyCurrentLowerLimit = MIN_SCALED_SUPPLY_AMPS;
            scaled.StatorCurrentLimit = MIN_SCALED_STATOR_AMPS;
        } else {
            if (scaled.SupplyCurrentLimitEnable) {
                scaled.SupplyCurrentLimit = Math.max(
                    MIN_SCALED_SUPPLY_AMPS,
                    baseLimits.SupplyCurrentLimit * effectiveScale
                );
                scaled.SupplyCurrentLowerLimit = Math.min(
                    scaled.SupplyCurrentLimit,
                    Math.max(
                        MIN_SCALED_SUPPLY_AMPS,
                        baseLimits.SupplyCurrentLowerLimit * effectiveScale
                    )
                );
            }
            if (scaled.StatorCurrentLimitEnable) {
                // Keep stator slightly more generous than supply to preserve low-speed control
                double statorFactor = Math.min(1.0, effectiveScale + 0.15 * (1.0 - effectiveScale));
                scaled.StatorCurrentLimit = Math.max(
                    MIN_SCALED_STATOR_AMPS,
                    baseLimits.StatorCurrentLimit * statorFactor
                );
            }
        }
        StatusCode code = motor.getConfigurator().apply(scaled, CONFIG_APPLY_TIMEOUT_SEC);
        if (code.isOK()) {
            lastAppliedScale = effectiveScale;
        }
    }
}
