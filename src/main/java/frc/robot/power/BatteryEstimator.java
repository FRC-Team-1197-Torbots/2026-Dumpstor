package frc.robot.power;

/**
 * Pure-Java online estimator for battery open-circuit voltage ({@code V_oc}),
 * internal resistance ({@code R_int = -dV/dI}), voltage sag, brownout risk score,
 * and estimated time-to-brownout.
 */
public class BatteryEstimator {

    /** Qualitative health classification of the active battery & primary power path. */
    public enum BatteryHealthStatus {
        ESTIMATING,
        GOOD,
        FAIR,
        DEGRADED,
        POOR_CHECK_WIRING
    }

    private static final double MIN_R_INT_OHMS = 0.008;
    private static final double MAX_R_INT_OHMS = 0.120;
    private static final double MIN_VOC_VOLTS = 9.0;
    private static final double MAX_VOC_VOLTS = 14.2;
    private static final double MAX_TTB_SECONDS = 30.0;

    private final PowerPolicyConfig config;

    private double vOcEst;
    private double rIntEst;
    private double vBattFiltered;
    private double prevVBattFiltered;
    private double voltageSlopeVps;
    private double prevCurrentA;
    private double confidence;

    // Exponentially weighted moments for online linear regression: V = V_oc - R_int * I
    private double s1;
    private double sI;
    private double sV;
    private double sII;
    private double sIV;

    private boolean initialized;

    public BatteryEstimator(PowerPolicyConfig config) {
        this.config = config;
        reset();
    }

    public final void reset() {
        this.vOcEst = config.nominalBatteryVoltageV();
        this.rIntEst = config.initialRIntOhms();
        this.vBattFiltered = config.nominalBatteryVoltageV();
        this.prevVBattFiltered = config.nominalBatteryVoltageV();
        this.voltageSlopeVps = 0.0;
        this.prevCurrentA = 0.0;
        this.confidence = 0.0;
        this.s1 = 0.0;
        this.sI = 0.0;
        this.sV = 0.0;
        this.sII = 0.0;
        this.sIV = 0.0;
        this.initialized = false;
    }

    /**
     * Advances the estimator by one control loop step.
     *
     * @param dtSeconds Loop period in seconds.
     * @param batteryVoltageV Measured battery/input voltage in Volts.
     * @param totalCurrentA Estimated total robot supply current in Amps.
     * @param isEnabled True when the robot is enabled.
     * @param isBrownedOut True when SystemCore reports an active brownout.
     */
    public void update(
        double dtSeconds,
        double batteryVoltageV,
        double totalCurrentA,
        boolean isEnabled,
        boolean isBrownedOut
    ) {
        double dt = (dtSeconds > 1e-4 && dtSeconds < 1.0) ? dtSeconds : 0.02;
        if (!Double.isFinite(batteryVoltageV) || batteryVoltageV < 0.5) {
            return;
        }
        double currentA = Double.isFinite(totalCurrentA) ? Math.max(0.0, totalCurrentA) : 0.0;

        if (!initialized) {
            vBattFiltered = batteryVoltageV;
            prevVBattFiltered = batteryVoltageV;
            if (batteryVoltageV >= MIN_VOC_VOLTS && batteryVoltageV <= MAX_VOC_VOLTS) {
                vOcEst = batteryVoltageV + currentA * rIntEst;
            }
            prevCurrentA = currentA;
            initialized = true;
            return;
        }

        // Light EMA (tau ~ 0.08s) to suppress single-tick ADC jitter for dV/dt
        double vAlpha = dt / (0.08 + dt);
        prevVBattFiltered = vBattFiltered;
        vBattFiltered += vAlpha * (batteryVoltageV - vBattFiltered);
        voltageSlopeVps = (vBattFiltered - prevVBattFiltered) / dt;

        // Resting V_oc anchor when load current is low and steady
        if (currentA <= 8.0 && Math.abs(currentA - prevCurrentA) < 3.0) {
            double restVoc = clamp(batteryVoltageV + currentA * rIntEst, MIN_VOC_VOLTS, MAX_VOC_VOLTS);
            vOcEst += 0.04 * (restVoc - vOcEst);
        }

        // Exponentially weighted recursive least squares (tau ~ 4.0s)
        // Skip points already clamped in brownout cutoff so we only fit linear Ohm's law region.
        if (!isBrownedOut && batteryVoltageV > config.brownoutVoltageV() + 0.15) {
            double lambda = Math.exp(-dt / 4.0);
            s1 = lambda * s1 + 1.0;
            sI = lambda * sI + currentA;
            sV = lambda * sV + batteryVoltageV;
            sII = lambda * sII + currentA * currentA;
            sIV = lambda * sIV + currentA * batteryVoltageV;

            if (s1 >= 15.0) {
                double meanI = sI / s1;
                double varI = Math.max(0.0, (sII / s1) - meanI * meanI);
                double stdI = Math.sqrt(varI);
                double denom = s1 * sII - sI * sI;

                // Require meaningful current excitation (>= 8 A std-dev) before trusting dV/dI slope
                if (denom > 1e-6 && stdI >= 8.0) {
                    double slope = (s1 * sIV - sI * sV) / denom;
                    double rCandidate = -slope;
                    double vOcCandidate = (sV - slope * sI) / s1;

                    if (rCandidate >= 0.005 && rCandidate <= 0.150
                        && vOcCandidate >= MIN_VOC_VOLTS && vOcCandidate <= MAX_VOC_VOLTS) {
                        double clampedR = clamp(rCandidate, MIN_R_INT_OHMS, MAX_R_INT_OHMS);
                        double clampedVoc = clamp(vOcCandidate, MIN_VOC_VOLTS, MAX_VOC_VOLTS);
                        double blend = isEnabled ? 0.12 : 0.05;
                        rIntEst += blend * (clampedR - rIntEst);
                        vOcEst += 0.08 * (clampedVoc - vOcEst);
                    }
                    confidence = clamp((stdI - 8.0) / 30.0, 0.0, 1.0);
                }
            }
        }

        prevCurrentA = currentA;
    }

    public double getOpenCircuitVoltageV() {
        return vOcEst;
    }

    public double getInternalResistanceOhms() {
        return rIntEst;
    }

    public double getFilteredBatteryVoltageV() {
        return vBattFiltered;
    }

    public double getVoltageSagV() {
        return Math.max(0.0, vOcEst - vBattFiltered);
    }

    public double getVoltageSlopeVps() {
        return voltageSlopeVps;
    }

    public double getConfidence() {
        return confidence;
    }

    /** Estimated steady current (A) at which battery terminal voltage hits brownout threshold. */
    public double getMaxSafeCurrentAmps() {
        double headroomV = Math.max(0.0, vOcEst - config.brownoutVoltageV());
        return headroomV / Math.max(MIN_R_INT_OHMS, rIntEst);
    }

    /** Predicted terminal voltage (V) under a 100A load. */
    public double getPredictedVoltageAt100AV() {
        return Math.max(0.0, vOcEst - 100.0 * rIntEst);
    }

    /** Estimated seconds until brownout at current voltage drop rate (capped at 30s). */
    public double getTimeToBrownoutSeconds(double rawBatteryVoltageV, boolean isBrownedOut) {
        if (isBrownedOut || rawBatteryVoltageV <= config.brownoutVoltageV()) {
            return 0.0;
        }
        if (voltageSlopeVps < -0.25) {
            double margin = rawBatteryVoltageV - config.brownoutVoltageV();
            return clamp(margin / (-voltageSlopeVps), 0.0, MAX_TTB_SECONDS);
        }
        return MAX_TTB_SECONDS;
    }

    /** Normalized brownout risk score in [0.0, 1.0]. */
    public double getBrownoutRiskScore(
        double rawBatteryVoltageV,
        double totalCurrentA,
        boolean isBrownedOut
    ) {
        if (isBrownedOut || rawBatteryVoltageV <= config.brownoutVoltageV()) {
            return 1.0;
        }
        double denomV = Math.max(0.25, config.warningVoltageV() - config.brownoutVoltageV());
        double voltageRisk = clamp((config.warningVoltageV() - rawBatteryVoltageV) / denomV, 0.0, 1.0);

        double safeI = Math.max(40.0, getMaxSafeCurrentAmps());
        double currentRisk = clamp(totalCurrentA / safeI, 0.0, 1.2);

        double slopeRisk = voltageSlopeVps < -1.0
            ? clamp((-voltageSlopeVps - 1.0) / 8.0, 0.0, 0.45)
            : 0.0;

        return clamp(Math.max(voltageRisk, 0.70 * currentRisk + slopeRisk), 0.0, 1.0);
    }

    public BatteryHealthStatus getHealthStatus() {
        if (confidence < 0.20 && vOcEst >= 12.1) {
            return BatteryHealthStatus.ESTIMATING;
        }
        if (rIntEst > config.rIntPoorOhms() || vOcEst < 11.7) {
            return BatteryHealthStatus.POOR_CHECK_WIRING;
        }
        if (rIntEst > config.rIntWarnOhms() || vOcEst < 12.1) {
            return BatteryHealthStatus.DEGRADED;
        }
        if (rIntEst > 0.021) {
            return BatteryHealthStatus.FAIR;
        }
        return BatteryHealthStatus.GOOD;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
