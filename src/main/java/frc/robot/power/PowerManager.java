package frc.robot.power;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.StringJoiner;
import java.util.function.Consumer;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.can.CANStatus;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

/**
 * Portable, self-contained AI-ready power management, diagnostics, and brownout-protection system
 * for WPILib 2027 SystemCore + Phoenix 6 robots.
 *
 * <p>Drop the {@code frc.robot.power} package into any 2027+ robot project, register motors from each
 * subsystem via {@link #registerTalonFX}, and call {@link #periodic()} from {@code robotPeriodic()}.
 */
public class PowerManager {

    /**
     * Abstraction over SystemCore / HAL / PDP readings so {@link PowerManager} can be unit-tested
     * without physical hardware.
     */
    public interface SystemHealthProvider {
        SystemHealthReading read(List<CANPort> ports);
    }

    public record SystemHealthReading(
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
        boolean isEnabled,
        double pdpTotalCurrentA,
        double pdpVoltageV,
        boolean pdpAvailable,
        Map<String, PowerDiagnosticsSnapshot.CanBusHealth> canBusHealth
    ) {}

    private static final class MotorTracker {
        final MotorPowerSource source;
        final String fullKey;
        double stallElapsedSeconds = 0.0;
        boolean stalled = false;
        double appliedScale = 1.0;

        MotorTracker(MotorPowerSource source) {
            this.source = source;
            this.fullKey = source.subsystemName() + "/" + source.motorName();
        }
    }

    private static final class SubsystemAccumulator {
        final String name;
        double supplyCurrentAmps = 0.0;
        double statorCurrentAmps = 0.0;
        double powerWatts = 0.0;
        double energyWh = 0.0;
        double peakSupplyCurrentAmps = 0.0;
        int motorCount = 0;

        SubsystemAccumulator(String name) {
            this.name = name;
        }

        void resetTick() {
            supplyCurrentAmps = 0.0;
            statorCurrentAmps = 0.0;
            powerWatts = 0.0;
            motorCount = 0;
        }

        void add(MotorPowerSample sample, double dtSeconds) {
            double supply = Math.abs(sample.supplyCurrentAmps());
            double stator = Math.abs(sample.statorCurrentAmps());
            double watts = sample.electricalPowerWatts();
            supplyCurrentAmps += supply;
            statorCurrentAmps += stator;
            powerWatts += watts;
            energyWh += watts * (dtSeconds / 3600.0);
            motorCount++;
        }

        void finalizeTick() {
            if (supplyCurrentAmps > peakSupplyCurrentAmps) {
                peakSupplyCurrentAmps = supplyCurrentAmps;
            }
        }
    }

    private final PowerPolicyConfig config;
    private final PowerTelemetrySink sink;
    private final SystemHealthProvider systemProvider;
    private final BatteryEstimator batteryEstimator;

    private final List<MotorTracker> motors = new ArrayList<>();
    private final Map<String, MotorTracker> motorsByKey = new LinkedHashMap<>();
    private final Map<String, List<BaseStatusSignal>> signalsByBus = new LinkedHashMap<>();
    private final Map<String, SubsystemAccumulator> subsystemAccumulators = new LinkedHashMap<>();
    private final Map<CANPort, CANBus> phoenixCanBuses = new LinkedHashMap<>();
    private final List<PairedMotorWatch> pairedWatches = new ArrayList<>();
    private final List<Consumer<LoadShedTier>> shedListeners = new ArrayList<>();

    private PowerDistribution powerDistribution;
    private TunableBoolean tunableLoadSheddingEnabled;

    private double lastTimestampSeconds = Double.NaN;
    private double totalEnergyWh = 0.0;
    private int brownoutEventCount = 0;
    private double cumulativeBrownoutSeconds = 0.0;
    private boolean prevBrownedOut = false;

    private LoadShedTier activeShedTier = LoadShedTier.NORMAL;
    private LoadShedTier appliedShedTier = LoadShedTier.NORMAL;
    private double belowTierHoldSeconds = 0.0;
    private boolean lastLoadSheddingEnabled;

    private PowerDiagnosticsSnapshot latestSnapshot;
    private boolean prevHighCanUtil = false;
    private boolean prevBadBattery = false;
    private String prevStallSummary = "";
    private String prevFightSummary = "";

    public PowerManager() {
        this(PowerPolicyConfig.defaults());
    }

    public PowerManager(PowerPolicyConfig config) {
        this.config = config;
        this.sink = new WpilibPowerTelemetrySink(
            config.enableDataLog(),
            config.enableTelemetryPublishing(),
            config.enableSignalLogger()
        );
        this.systemProvider = this::readWpilibSystemHealth;
        this.batteryEstimator = new BatteryEstimator(config);
        this.lastLoadSheddingEnabled = config.enableActiveLoadShedding();

        if (config.applyBrownoutVoltagesToController()) {
            RobotController.setBrownoutVoltages(config.brownoutVoltageV(), config.recoveryVoltageV());
        }
        if (config.enableTelemetryPublishing()) {
            this.tunableLoadSheddingEnabled = Tunables.addBoolean(
                "Power/EnableLoadShedding",
                config.enableActiveLoadShedding()
            );
        }
    }

    /** Package/test constructor with injectable health provider and telemetry sink. */
    public PowerManager(
        PowerPolicyConfig config,
        SystemHealthProvider systemProvider,
        PowerTelemetrySink sink
    ) {
        this.config = config;
        this.systemProvider = systemProvider;
        this.sink = sink;
        this.batteryEstimator = new BatteryEstimator(config);
        this.lastLoadSheddingEnabled = config.enableActiveLoadShedding();
    }

    /** Optional PDP/PDH attachment for cross-checking total robot current and unaccounted loads. */
    public void attachPowerDistribution(PowerDistribution pdp) {
        this.powerDistribution = pdp;
    }

    /** Registers a Phoenix 6 TalonFX using its current limits configuration as the baseline. */
    public String registerTalonFX(
        String subsystemName,
        String motorName,
        TalonFX motor,
        PowerPriority priority,
        double supplyLimitAmps,
        double supplyLowerAmps,
        double supplyLowerTimeSec,
        double statorLimitAmps,
        boolean allowDynamicScaling
    ) {
        CurrentLimitsConfigs baseLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(supplyLimitAmps)
            .withSupplyCurrentLowerLimit(supplyLowerAmps)
            .withSupplyCurrentLowerTime(supplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(statorLimitAmps);

        return registerTalonFX(
            subsystemName,
            motorName,
            motor,
            priority,
            baseLimits,
            allowDynamicScaling
        );
    }

    public String registerTalonFX(
        String subsystemName,
        String motorName,
        TalonFX motor,
        PowerPriority priority,
        CurrentLimitsConfigs baseLimits,
        boolean allowDynamicScaling
    ) {
        TalonFXPowerSource source = new TalonFXPowerSource(
            subsystemName,
            motorName,
            motor,
            priority,
            baseLimits,
            allowDynamicScaling
        );
        return registerMotorSource(source);
    }

    public String registerMotorSource(MotorPowerSource source) {
        MotorTracker tracker = new MotorTracker(source);
        motors.add(tracker);
        motorsByKey.put(tracker.fullKey, tracker);
        subsystemAccumulators.computeIfAbsent(source.subsystemName(), SubsystemAccumulator::new);

        List<BaseStatusSignal> sigs = source.statusSignals();
        if (!sigs.isEmpty()) {
            signalsByBus
                .computeIfAbsent(source.busName(), k -> new ArrayList<>())
                .addAll(sigs);
        }
        return tracker.fullKey;
    }

    /** Registers a coupled motor pair (keys returned by {@link #registerTalonFX}) for skew/fighting detection. */
    public void registerPairedMotors(
        String pairName,
        String motorKeyA,
        String motorKeyB,
        boolean sameMotionPolarity,
        double maxPositionSkewRots,
        double minFightCurrentAmps,
        double minFightDurationSeconds
    ) {
        pairedWatches.add(new PairedMotorWatch(
            pairName,
            motorKeyA,
            motorKeyB,
            sameMotionPolarity,
            maxPositionSkewRots,
            minFightCurrentAmps,
            minFightDurationSeconds
        ));
    }

    /** Registers a callback notified whenever the active {@link LoadShedTier} changes. */
    public void registerLoadShedListener(Consumer<LoadShedTier> listener) {
        shedListeners.add(listener);
    }

    public LoadShedTier getActiveShedTier() {
        return activeShedTier;
    }

    public PowerDiagnosticsSnapshot getLatestSnapshot() {
        return latestSnapshot;
    }

    /** Runs one 50 Hz sampling, estimation, load-shedding, and logging cycle. */
    public void periodic() {
        refreshAllBusSignals();

        SystemHealthReading sys = systemProvider.read(config.monitoredCanPorts());
        double dt = computeDtSeconds(sys.timestampSeconds());

        if (sys.isBrownedOut()) {
            if (!prevBrownedOut) {
                brownoutEventCount++;
            }
            cumulativeBrownoutSeconds += dt;
        }

        for (SubsystemAccumulator acc : subsystemAccumulators.values()) {
            acc.resetTick();
        }

        Map<String, MotorPowerSample> tickSamples = new LinkedHashMap<>(motors.size());
        double motorSupplySumA = 0.0;
        String topMotorName = "None";
        double topMotorCurrentA = 0.0;
        boolean anyThermalWarning = false;
        StringJoiner stalledJoiner = new StringJoiner(", ");

        for (MotorTracker tracker : motors) {
            MotorPowerSource src = tracker.source;
            MotorPowerSource.RawMotorReading raw = src.sample();

            boolean isStallCond = raw.connected()
                && Math.abs(raw.statorCurrentAmps()) >= config.stallCurrentAmps()
                && Math.abs(raw.velocityRPS()) <= config.stallVelocityRPS()
                && Math.abs(raw.appliedVoltageV()) >= config.stallMinVoltageV();

            if (isStallCond) {
                tracker.stallElapsedSeconds += dt;
            } else {
                tracker.stallElapsedSeconds = Math.max(0.0, tracker.stallElapsedSeconds - 2.0 * dt);
            }
            tracker.stalled = tracker.stallElapsedSeconds >= config.stallDurationSeconds();

            if (tracker.stalled) {
                stalledJoiner.add(tracker.fullKey);
            }
            if (raw.tempCelsius() >= config.thermalWarnCelsius()) {
                anyThermalWarning = true;
            }

            double supplyAbs = Math.abs(raw.supplyCurrentAmps());
            motorSupplySumA += supplyAbs;
            if (supplyAbs > topMotorCurrentA) {
                topMotorCurrentA = supplyAbs;
                topMotorName = tracker.fullKey;
            }

            MotorPowerSample sample = new MotorPowerSample(
                src.subsystemName(),
                src.motorName(),
                src.priority(),
                raw.supplyCurrentAmps(),
                raw.statorCurrentAmps(),
                raw.appliedVoltageV(),
                raw.supplyVoltageV(),
                raw.velocityRPS(),
                raw.positionRots(),
                raw.tempCelsius(),
                tracker.appliedScale,
                raw.connected(),
                tracker.stalled
            );
            tickSamples.put(tracker.fullKey, sample);
            subsystemAccumulators.get(src.subsystemName()).add(sample, dt);
            logMotorSample(tracker.fullKey, sample);
        }

        String topSubsystemName = "None";
        double topSubsystemCurrentA = 0.0;
        Map<String, PowerDiagnosticsSnapshot.SubsystemPowerSummary> subsystemSummaries =
            new LinkedHashMap<>();

        for (SubsystemAccumulator acc : subsystemAccumulators.values()) {
            acc.finalizeTick();
            if (acc.supplyCurrentAmps > topSubsystemCurrentA) {
                topSubsystemCurrentA = acc.supplyCurrentAmps;
                topSubsystemName = acc.name;
            }
            subsystemSummaries.put(
                acc.name,
                new PowerDiagnosticsSnapshot.SubsystemPowerSummary(
                    acc.name,
                    acc.supplyCurrentAmps,
                    acc.statorCurrentAmps,
                    acc.powerWatts,
                    acc.energyWh,
                    acc.peakSupplyCurrentAmps,
                    acc.motorCount
                )
            );
        }

        double estimatedTotalCurrentA = sys.pdpAvailable() && sys.pdpTotalCurrentA() > 0.1
            ? Math.max(sys.pdpTotalCurrentA(), motorSupplySumA + config.quiescentCurrentAmps())
            : motorSupplySumA + config.quiescentCurrentAmps();

        double unaccountedCurrentA = sys.pdpAvailable()
            ? sys.pdpTotalCurrentA() - motorSupplySumA
            : 0.0;

        double totalPowerWatts = estimatedTotalCurrentA * Math.max(0.0, sys.batteryVoltageV());
        totalEnergyWh += totalPowerWatts * (dt / 3600.0);

        batteryEstimator.update(
            dt,
            sys.batteryVoltageV(),
            estimatedTotalCurrentA,
            sys.isEnabled(),
            sys.isBrownedOut()
        );

        double riskScore = batteryEstimator.getBrownoutRiskScore(
            sys.batteryVoltageV(),
            estimatedTotalCurrentA,
            sys.isBrownedOut()
        );
        double timeToBrownoutSec = batteryEstimator.getTimeToBrownoutSeconds(
            sys.batteryVoltageV(),
            sys.isBrownedOut()
        );

        StringJoiner fightJoiner = new StringJoiner(", ");
        boolean anyFight = false;
        for (PairedMotorWatch watch : pairedWatches) {
            MotorPowerSample sampleA = tickSamples.get(watch.motorKeyA());
            MotorPowerSample sampleB = tickSamples.get(watch.motorKeyB());
            if (watch.update(dt, sampleA, sampleB)) {
                anyFight = true;
                fightJoiner.add(watch.pairName() + String.format("(skew=%.2f)", watch.lastPositionSkewRots()));
            }
        }

        LoadShedTier recommendedTier = computeDesiredShedTier(
            sys.batteryVoltageV(),
            estimatedTotalCurrentA,
            riskScore,
            sys.isBrownedOut()
        );
        updateLoadSheddingState(dt, recommendedTier);

        double topSubsystemSharePct = estimatedTotalCurrentA > 1e-3
            ? (100.0 * topSubsystemCurrentA / estimatedTotalCurrentA)
            : 0.0;
        String stalledSummary = stalledJoiner.toString();
        String fightSummary = fightJoiner.toString();
        boolean anyStall = !stalledSummary.isEmpty();

        PowerDiagnosticsSnapshot snapshot = new PowerDiagnosticsSnapshot(
            sys.timestampSeconds(),
            sys.batteryVoltageV(),
            sys.inputVoltageV(),
            sys.rail3V3VoltageV(),
            sys.rail3V3CurrentA(),
            sys.rail3V3Enabled(),
            sys.rail3V3FaultCount(),
            sys.cpuTempCelsius(),
            sys.isBrownedOut(),
            sys.isSysActive(),
            brownoutEventCount,
            cumulativeBrownoutSeconds,
            motorSupplySumA,
            estimatedTotalCurrentA,
            totalPowerWatts,
            totalEnergyWh,
            sys.pdpTotalCurrentA(),
            unaccountedCurrentA,
            batteryEstimator.getOpenCircuitVoltageV(),
            batteryEstimator.getInternalResistanceOhms(),
            batteryEstimator.getVoltageSagV(),
            batteryEstimator.getVoltageSlopeVps(),
            batteryEstimator.getMaxSafeCurrentAmps(),
            batteryEstimator.getPredictedVoltageAt100AV(),
            batteryEstimator.getConfidence(),
            batteryEstimator.getHealthStatus(),
            riskScore,
            timeToBrownoutSec,
            recommendedTier,
            activeShedTier,
            topSubsystemName,
            topSubsystemCurrentA,
            topSubsystemSharePct,
            topMotorName,
            topMotorCurrentA,
            anyStall,
            stalledSummary,
            anyFight,
            fightSummary,
            anyThermalWarning,
            Collections.unmodifiableMap(subsystemSummaries),
            sys.canBusHealth()
        );
        this.latestSnapshot = snapshot;

        logSnapshot(snapshot, sys.pdpAvailable(), sys.pdpVoltageV());
        emitAlertsAndEvents(snapshot);

        prevBrownedOut = sys.isBrownedOut();
    }

    private void refreshAllBusSignals() {
        for (List<BaseStatusSignal> busSignals : signalsByBus.values()) {
            if (!busSignals.isEmpty()) {
                BaseStatusSignal.refreshAll(busSignals);
            }
        }
    }

    private double computeDtSeconds(double timestampSeconds) {
        if (!Double.isFinite(lastTimestampSeconds)) {
            lastTimestampSeconds = timestampSeconds;
            return 0.02;
        }
        double dt = timestampSeconds - lastTimestampSeconds;
        lastTimestampSeconds = timestampSeconds;
        if (!Double.isFinite(dt) || dt <= 1e-4 || dt > 0.5) {
            return 0.02;
        }
        return dt;
    }

    private LoadShedTier computeDesiredShedTier(
        double batteryVoltageV,
        double totalCurrentA,
        double riskScore,
        boolean isBrownedOut
    ) {
        if (isBrownedOut || batteryVoltageV <= config.emergencyVoltageV() || riskScore >= 0.90) {
            return LoadShedTier.EMERGENCY;
        }
        if (batteryVoltageV <= config.criticalVoltageV()
            || totalCurrentA >= config.criticalSupplyBudgetAmps()
            || riskScore >= 0.72) {
            return LoadShedTier.CRITICAL;
        }
        if (batteryVoltageV <= config.warningVoltageV()
            || totalCurrentA >= config.totalSupplyBudgetAmps()
            || riskScore >= 0.45) {
            return LoadShedTier.ELEVATED;
        }
        return LoadShedTier.NORMAL;
    }

    private void updateLoadSheddingState(double dtSeconds, LoadShedTier desiredTier) {
        boolean sheddingEnabled = tunableLoadSheddingEnabled != null
            ? tunableLoadSheddingEnabled.get()
            : config.enableActiveLoadShedding();

        LoadShedTier targetActiveTier = sheddingEnabled ? desiredTier : LoadShedTier.NORMAL;

        if (targetActiveTier.severity() > activeShedTier.severity()) {
            // Escalate immediately to prevent brownout
            activeShedTier = targetActiveTier;
            belowTierHoldSeconds = 0.0;
        } else if (targetActiveTier.severity() < activeShedTier.severity()) {
            belowTierHoldSeconds += dtSeconds;
            if (belowTierHoldSeconds >= config.minShedHoldSeconds() || !sheddingEnabled) {
                activeShedTier = targetActiveTier;
                belowTierHoldSeconds = 0.0;
            }
        } else {
            belowTierHoldSeconds = 0.0;
        }

        if (activeShedTier != appliedShedTier || sheddingEnabled != lastLoadSheddingEnabled) {
            appliedShedTier = activeShedTier;
            lastLoadSheddingEnabled = sheddingEnabled;

            for (MotorTracker tracker : motors) {
                double scale = sheddingEnabled
                    ? tracker.source.priority().scaleForTier(activeShedTier)
                    : 1.0;
                tracker.appliedScale = scale;
                tracker.source.applyCurrentLimitScale(scale);
            }
            for (Consumer<LoadShedTier> listener : shedListeners) {
                listener.accept(activeShedTier);
            }
            sink.logEvent("LoadShedTier -> " + activeShedTier + " (enabled=" + sheddingEnabled + ")");
        }
    }

    private void logMotorSample(String key, MotorPowerSample s) {
        String prefix = "Power/Motors/" + key + "/";
        sink.logDouble(prefix + "SupplyCurrent_A", s.supplyCurrentAmps(), false);
        sink.logDouble(prefix + "StatorCurrent_A", s.statorCurrentAmps(), false);
        sink.logDouble(prefix + "AppliedVoltage_V", s.appliedVoltageV(), false);
        sink.logDouble(prefix + "SupplyVoltage_V", s.supplyVoltageV(), false);
        sink.logDouble(prefix + "Velocity_RPS", s.velocityRPS(), false);
        sink.logDouble(prefix + "Position_Rots", s.positionRots(), false);
        sink.logDouble(prefix + "Temp_C", s.tempCelsius(), false);
        sink.logDouble(prefix + "CurrentScale", s.currentScaleApplied(), false);
        sink.logBoolean(prefix + "IsStalled", s.stalled(), false);
    }

    private void logSnapshot(PowerDiagnosticsSnapshot s, boolean pdpAvailable, double pdpVoltageV) {
        sink.logDouble("Power/System/BatteryVoltage_V", s.batteryVoltageV(), true);
        sink.logDouble("Power/System/InputVoltage_V", s.inputVoltageV(), true);
        sink.logDouble("Power/System/Rail3V3Voltage_V", s.rail3V3VoltageV(), true);
        sink.logDouble("Power/System/Rail3V3Current_A", s.rail3V3CurrentA(), true);
        sink.logBoolean("Power/System/Rail3V3Enabled", s.rail3V3Enabled(), true);
        sink.logLong("Power/System/Rail3V3Faults", s.rail3V3FaultCount(), true);
        sink.logDouble("Power/System/CPUTemp_C", s.cpuTempCelsius(), true);
        sink.logBoolean("Power/System/IsBrownedOut", s.isBrownedOut(), true);
        sink.logBoolean("Power/System/IsSysActive", s.isSysActive(), true);
        sink.logLong("Power/System/BrownoutCount", s.brownoutEventCount(), true);
        sink.logDouble("Power/System/CumulativeBrownout_s", s.cumulativeBrownoutSeconds(), false);
        sink.logDouble("Power/System/MotorSupplyCurrent_A", s.estimatedMotorSupplyCurrentA(), true);
        sink.logDouble("Power/System/EstimatedTotalCurrent_A", s.estimatedTotalCurrentA(), true);
        sink.logDouble("Power/System/EstimatedTotalPower_W", s.estimatedTotalPowerWatts(), true);
        sink.logDouble("Power/System/TotalEnergy_Wh", s.totalEnergyWh(), true);
        if (pdpAvailable) {
            sink.logDouble("Power/System/PDPVoltage_V", pdpVoltageV, true);
            sink.logDouble("Power/System/PDPTotalCurrent_A", s.pdpTotalCurrentA(), true);
            sink.logDouble("Power/System/UnaccountedCurrent_A", s.unaccountedCurrentA(), true);
        }

        sink.logDouble("Power/Battery/OpenCircuitVoltage_V", s.openCircuitVoltageV(), true);
        sink.logDouble("Power/Battery/InternalResistance_Ohms", s.internalResistanceOhms(), true);
        sink.logDouble("Power/Battery/VoltageSag_V", s.voltageSagV(), true);
        sink.logDouble("Power/Battery/MaxSafeCurrent_A", s.maxSafeCurrentA(), true);
        sink.logDouble("Power/Battery/PredictedVoltageAt100A_V", s.predictedVoltageAt100AV(), true);
        sink.logDouble("Power/Battery/Confidence", s.estimatorConfidence(), true);
        sink.logString("Power/Battery/HealthStatus", s.batteryHealthStatus().name(), true);

        sink.logDouble("Power/AI/BrownoutRiskScore", s.brownoutRiskScore(), true);
        sink.logDouble("Power/AI/TimeToBrownout_s", s.timeToBrownoutSeconds(), true);
        sink.logDouble("Power/AI/VoltageSlope_Vps", s.voltageSlopeVps(), true);
        sink.logString("Power/AI/RecommendedShedTier", s.recommendedShedTier().name(), true);
        sink.logString("Power/AI/LoadShedTier", s.activeShedTier().name(), true);
        sink.logString("Power/AI/TopSubsystem", s.topSubsystemName(), true);
        sink.logDouble("Power/AI/TopSubsystemCurrent_A", s.topSubsystemCurrentA(), true);
        sink.logDouble("Power/AI/TopSubsystemSharePct", s.topSubsystemSharePct(), true);
        sink.logString("Power/AI/TopMotor", s.topMotorName(), true);
        sink.logDouble("Power/AI/TopMotorCurrent_A", s.topMotorCurrentA(), true);
        sink.logBoolean("Power/AI/StallDetected", s.anyStallDetected(), true);
        sink.logString("Power/AI/StalledMotors", s.stalledMotorsSummary(), true);
        sink.logBoolean("Power/AI/DifferentialFightDetected", s.anyDifferentialFightDetected(), true);
        sink.logString("Power/AI/DifferentialFightMotors", s.differentialFightSummary(), true);
        sink.logBoolean("Power/AI/ThermalWarning", s.anyThermalWarning(), true);

        for (var entry : s.subsystemSummaries().entrySet()) {
            String subPrefix = "Power/Subsystems/" + entry.getKey() + "/";
            PowerDiagnosticsSnapshot.SubsystemPowerSummary sub = entry.getValue();
            sink.logDouble(subPrefix + "SupplyCurrent_A", sub.supplyCurrentAmps(), true);
            sink.logDouble(subPrefix + "StatorCurrent_A", sub.statorCurrentAmps(), true);
            sink.logDouble(subPrefix + "Power_W", sub.powerWatts(), true);
            sink.logDouble(subPrefix + "Energy_Wh", sub.energyWh(), false);
            sink.logDouble(subPrefix + "PeakSupplyCurrent_A", sub.peakSupplyCurrentAmps(), true);
        }

        for (var entry : s.canBusHealth().entrySet()) {
            String canPrefix = "Power/CAN/" + entry.getKey() + "/";
            PowerDiagnosticsSnapshot.CanBusHealth can = entry.getValue();
            sink.logDouble(canPrefix + "UtilizationPct", can.utilizationPct(), true);
            sink.logLong(canPrefix + "BusOffCount", can.busOffCount(), true);
            sink.logLong(canPrefix + "TxFullCount", can.txFullCount(), true);
            sink.logLong(canPrefix + "ReceiveErrorCount", can.receiveErrorCount(), true);
            sink.logLong(canPrefix + "TransmitErrorCount", can.transmitErrorCount(), true);
        }

        // Mirror high-value power markers into SignalLogger (.hoot) for time-aligned debugging
        sink.logSignalDouble("Power/BatteryVoltage_V", s.batteryVoltageV(), "V");
        sink.logSignalDouble("Power/EstimatedTotalCurrent_A", s.estimatedTotalCurrentA(), "A");
        sink.logSignalDouble("Power/BrownoutRiskScore", s.brownoutRiskScore(), "ratio");
        sink.logSignalDouble("Power/RInt_Ohms", s.internalResistanceOhms(), "ohm");
        sink.logSignalDouble("Power/TopSubsystemCurrent_A", s.topSubsystemCurrentA(), "A");
        sink.logSignalString("Power/LoadShedTier", s.activeShedTier().name());
        sink.logSignalString("Power/TopSubsystem", s.topSubsystemName());
    }

    private void emitAlertsAndEvents(PowerDiagnosticsSnapshot s) {
        if (s.isBrownedOut() && !prevBrownedOut) {
            sink.logEvent(String.format(
                "BROWNOUT #%d! Vbatt=%.2fV, I_est=%.1fA, TopSub=%s(%.1fA), TopMotor=%s(%.1fA), Rint=%.1fmOhm",
                s.brownoutEventCount(),
                s.batteryVoltageV(),
                s.estimatedTotalCurrentA(),
                s.topSubsystemName(),
                s.topSubsystemCurrentA(),
                s.topMotorName(),
                s.topMotorCurrentA(),
                s.internalResistanceOhms() * 1000.0
            ));
        }

        sink.setAlert(
            "brownout_active",
            PowerTelemetrySink.AlertLevel.HIGH,
            s.isBrownedOut() || s.activeShedTier() == LoadShedTier.EMERGENCY,
            String.format(
                "Power EMERGENCY: Vbatt=%.2fV, I=%.0fA, Top=%s (%.0fA)",
                s.batteryVoltageV(),
                s.estimatedTotalCurrentA(),
                s.topSubsystemName(),
                s.topSubsystemCurrentA()
            )
        );

        boolean badBattery = s.batteryHealthStatus() == BatteryEstimator.BatteryHealthStatus.DEGRADED
            || s.batteryHealthStatus() == BatteryEstimator.BatteryHealthStatus.POOR_CHECK_WIRING;
        sink.setAlert(
            "battery_health",
            s.batteryHealthStatus() == BatteryEstimator.BatteryHealthStatus.POOR_CHECK_WIRING
                ? PowerTelemetrySink.AlertLevel.HIGH
                : PowerTelemetrySink.AlertLevel.MEDIUM,
            badBattery,
            String.format(
                "Battery %s: Voc=%.2fV, Rint=%.1f mOhm, MaxSafeI=%.0fA",
                s.batteryHealthStatus(),
                s.openCircuitVoltageV(),
                s.internalResistanceOhms() * 1000.0,
                s.maxSafeCurrentA()
            )
        );
        if (badBattery && !prevBadBattery) {
            sink.logEvent(String.format(
                "Battery health degraded (%s): Voc=%.2fV, Rint=%.1f mOhm",
                s.batteryHealthStatus(),
                s.openCircuitVoltageV(),
                s.internalResistanceOhms() * 1000.0
            ));
        }
        prevBadBattery = badBattery;

        sink.setAlert(
            "motor_stall",
            PowerTelemetrySink.AlertLevel.MEDIUM,
            s.anyStallDetected(),
            "Motor stall detected: " + s.stalledMotorsSummary()
        );
        if (s.anyStallDetected() && !s.stalledMotorsSummary().equals(prevStallSummary)) {
            sink.logEvent("Motor stall detected: " + s.stalledMotorsSummary());
        }
        prevStallSummary = s.stalledMotorsSummary();

        sink.setAlert(
            "motor_fight",
            PowerTelemetrySink.AlertLevel.HIGH,
            s.anyDifferentialFightDetected(),
            "Coupled motor fighting/skew: " + s.differentialFightSummary()
        );
        if (s.anyDifferentialFightDetected() && !s.differentialFightSummary().equals(prevFightSummary)) {
            sink.logEvent("Coupled motor fighting/skew: " + s.differentialFightSummary());
        }
        prevFightSummary = s.differentialFightSummary();

        boolean highCan = false;
        StringBuilder canAlertText = new StringBuilder();
        for (PowerDiagnosticsSnapshot.CanBusHealth can : s.canBusHealth().values()) {
            if (can.utilizationPct() >= config.canUtilizationWarnRatio() * 100.0 || can.busOffCount() > 0) {
                highCan = true;
                if (!canAlertText.isEmpty()) {
                    canAlertText.append("; ");
                }
                canAlertText.append(String.format(
                    "%s util=%.0f%% busOff=%d txFull=%d",
                    can.busName(),
                    can.utilizationPct(),
                    can.busOffCount(),
                    can.txFullCount()
                ));
            }
        }
        sink.setAlert(
            "can_health",
            PowerTelemetrySink.AlertLevel.MEDIUM,
            highCan,
            "CAN warning: " + canAlertText
        );
        if (highCan && !prevHighCanUtil) {
            sink.logEvent("CAN warning: " + canAlertText);
        }
        prevHighCanUtil = highCan;
    }

    private SystemHealthReading readWpilibSystemHealth(List<CANPort> ports) {
        Map<String, PowerDiagnosticsSnapshot.CanBusHealth> busMap = new LinkedHashMap<>();
        for (CANPort port : ports) {
            CANBus phoenixBus = phoenixCanBuses.computeIfAbsent(port, CANBus::new);
            CANBus.CANBusStatus p6Status = phoenixBus.getStatus();
            if (p6Status.Status != null && p6Status.Status.isOK()) {
                double utilPct = p6Status.BusUtilization <= 1.0f
                    ? p6Status.BusUtilization * 100.0
                    : p6Status.BusUtilization;
                busMap.put(
                    port.name(),
                    new PowerDiagnosticsSnapshot.CanBusHealth(
                        port.name(),
                        utilPct,
                        (int) p6Status.BusOffCount,
                        (int) p6Status.TxFullCount,
                        p6Status.REC,
                        p6Status.TEC
                    )
                );
            } else {
                CANStatus status = RobotController.getCANStatus(port);
                double utilPct = status.percentBusUtilization <= 1.0
                    ? status.percentBusUtilization * 100.0
                    : status.percentBusUtilization;
                busMap.put(
                    port.name(),
                    new PowerDiagnosticsSnapshot.CanBusHealth(
                        port.name(),
                        utilPct,
                        status.busOffCount,
                        status.txFullCount,
                        status.receiveErrorCount,
                        status.transmitErrorCount
                    )
                );
            }
        }

        boolean pdpAvailable = powerDistribution != null;
        double pdpCurrent = pdpAvailable ? powerDistribution.getTotalCurrent() : 0.0;
        double pdpVoltage = pdpAvailable ? powerDistribution.getVoltage() : 0.0;

        return new SystemHealthReading(
            Timer.getTimestamp(),
            RobotController.getBatteryVoltage(),
            RobotController.getInputVoltage(),
            RobotController.getVoltage3V3(),
            RobotController.getCurrent3V3(),
            RobotController.getEnabled3V3(),
            RobotController.getFaultCount3V3(),
            RobotController.getCPUTemp(),
            RobotController.isBrownedOut(),
            RobotController.isSysActive(),
            RobotState.isEnabled(),
            pdpCurrent,
            pdpVoltage,
            pdpAvailable,
            busMap
        );
    }
}
