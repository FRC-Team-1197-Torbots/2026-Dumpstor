package frc.robot.power;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;

class PowerManagerTest {

    private static final class FakeMotor implements MotorPowerSource {
        final String subsystem;
        final String motor;
        final PowerPriority priority;
        final double baseSupply;
        final double baseStator;

        double supplyA;
        double statorA;
        double voltsV;
        double velRPS;
        double posRots;
        double tempC = 32.0;
        boolean connected = true;
        double lastAppliedScale = 1.0;

        FakeMotor(String subsystem, String motor, PowerPriority priority, double baseSupply, double baseStator) {
            this.subsystem = subsystem;
            this.motor = motor;
            this.priority = priority;
            this.baseSupply = baseSupply;
            this.baseStator = baseStator;
        }

        @Override public String subsystemName() { return subsystem; }
        @Override public String motorName() { return motor; }
        @Override public String busName() { return "can_s0"; }
        @Override public PowerPriority priority() { return priority; }
        @Override public double baseSupplyLimitAmps() { return baseSupply; }
        @Override public double baseStatorLimitAmps() { return baseStator; }
        @Override public boolean supportsDynamicCurrentScaling() { return true; }

        @Override
        public RawMotorReading sample() {
            return new RawMotorReading(supplyA, statorA, voltsV, 12.0, velRPS, posRots, tempC, connected);
        }

        @Override
        public void applyCurrentLimitScale(double scale) {
            lastAppliedScale = scale;
        }
    }

    private static final class RecordingSink implements PowerTelemetrySink {
        final Map<String, Double> doubles = new HashMap<>();
        final Map<String, Boolean> booleans = new HashMap<>();
        final Map<String, String> strings = new HashMap<>();
        final Map<String, Boolean> activeAlerts = new HashMap<>();
        final List<String> events = new ArrayList<>();

        @Override public void logDouble(String key, double value, boolean pub) { doubles.put(key, value); }
        @Override public void logLong(String key, long value, boolean pub) {}
        @Override public void logBoolean(String key, boolean value, boolean pub) { booleans.put(key, value); }
        @Override public void logString(String key, String value, boolean pub) { strings.put(key, value); }
        @Override public void logSignalDouble(String key, double value, String unit) {}
        @Override public void logSignalString(String key, String value) {}
        @Override public void logEvent(String message) { events.add(message); }
        @Override public void setAlert(String id, AlertLevel level, boolean active, String text) {
            activeAlerts.put(id, active);
        }
    }

    private static final class MutableSystemState {
        double t = 0.0;
        double vbatt = 12.6;
        double rail3v3 = 3.30;
        double cpuTemp = 45.0;
        boolean brownedOut = false;
        boolean enabled = true;
        double canUtilPct = 25.0;
        int busOff = 0;

        PowerManager.SystemHealthReading read(List<CANPort> ports) {
            Map<String, PowerDiagnosticsSnapshot.CanBusHealth> cans = new HashMap<>();
            for (CANPort p : ports) {
                cans.put(p.name(), new PowerDiagnosticsSnapshot.CanBusHealth(p.name(), canUtilPct, busOff, 0, 0, 0));
            }
            return new PowerManager.SystemHealthReading(
                t, vbatt, vbatt, rail3v3, 0.25, true, 0, cpuTemp,
                brownedOut, !brownedOut, enabled, 0.0, 0.0, false, cans
            );
        }
    }

    @Test
    void batteryEstimatorTracksOpenCircuitVoltageAndInternalResistance() {
        PowerPolicyConfig cfg = PowerPolicyConfig.defaults();
        BatteryEstimator est = new BatteryEstimator(cfg);

        double trueVoc = 12.70;
        double trueRInt = 0.032; // 32 mOhm degraded battery
        for (int i = 0; i < 250; i++) {
            double current = (i % 40 < 20) ? 10.0 : 90.0;
            double vbatt = trueVoc - current * trueRInt;
            est.update(0.02, vbatt, current, true, false);
        }

        assertEquals(trueVoc, est.getOpenCircuitVoltageV(), 0.12);
        assertEquals(trueRInt, est.getInternalResistanceOhms(), 0.005);
        assertEquals(BatteryEstimator.BatteryHealthStatus.DEGRADED, est.getHealthStatus());
        assertTrue(est.getConfidence() > 0.5);
    }

    @Test
    void progressiveLoadSheddingStallAndAttributionWorkTogether() {
        PowerPolicyConfig cfg = PowerPolicyConfig.defaults();
        MutableSystemState sys = new MutableSystemState();
        RecordingSink sink = new RecordingSink();
        PowerManager pm = new PowerManager(cfg, sys::read, sink);

        FakeMotor drive = new FakeMotor("Drivetrain", "FL_Drive", PowerPriority.CRITICAL, 55.0, 120.0);
        FakeMotor drum = new FakeMotor("Drum", "Right1", PowerPriority.HIGH, 35.0, 45.0);
        FakeMotor roller = new FakeMotor("IntakeRollers", "Roller1", PowerPriority.LOW, 30.0, 40.0);
        FakeMotor deploy1 = new FakeMotor("IntakeDeploy", "Deploy1", PowerPriority.MEDIUM, 25.0, 30.0);
        FakeMotor deploy2 = new FakeMotor("IntakeDeploy", "Deploy2", PowerPriority.MEDIUM, 25.0, 30.0);

        pm.registerMotorSource(drive);
        pm.registerMotorSource(drum);
        pm.registerMotorSource(roller);
        String d1Key = pm.registerMotorSource(deploy1);
        String d2Key = pm.registerMotorSource(deploy2);
        pm.registerPairedMotors("Intake/DeployRack", d1Key, d2Key, false, 1.0, 15.0, 0.30);

        List<LoadShedTier> tierChanges = new ArrayList<>();
        pm.registerLoadShedListener(tierChanges::add);

        // Phase 1: Normal driving + roller stall + deploy fight
        drive.supplyA = 40.0; drive.statorA = 45.0; drive.voltsV = 8.0; drive.velRPS = 35.0;
        drum.supplyA = 65.0; drum.statorA = 70.0; drum.voltsV = 10.0; drum.velRPS = 66.0;
        roller.supplyA = 12.0; roller.statorA = 26.0; roller.voltsV = 9.0; roller.velRPS = 0.1; // stalled!
        deploy1.supplyA = 18.0; deploy1.statorA = 20.0; deploy1.voltsV = 4.0; deploy1.posRots = 10.0;
        // Same-sign stator current when sameMotionPolarity=false means fighting!
        deploy2.supplyA = 18.0; deploy2.statorA = 20.0; deploy2.voltsV = 4.0; deploy2.posRots = -8.0;

        for (int i = 0; i < 25; i++) {
            sys.t = i * 0.02;
            sys.vbatt = 11.4;
            pm.periodic();
        }

        PowerDiagnosticsSnapshot snap1 = pm.getLatestSnapshot();
        assertNotNull(snap1);
        assertEquals("Drum", snap1.topSubsystemName());
        assertEquals("Drum/Right1", snap1.topMotorName());
        assertTrue(snap1.anyStallDetected());
        assertTrue(snap1.stalledMotorsSummary().contains("IntakeRollers/Roller1"));
        assertTrue(snap1.anyDifferentialFightDetected());
        assertEquals(LoadShedTier.NORMAL, snap1.activeShedTier());

        // Phase 2: Voltage sags below critical (8.9V) -> immediate shed escalation!
        for (int i = 25; i < 35; i++) {
            sys.t = i * 0.02;
            sys.vbatt = 8.9;
            pm.periodic();
        }
        assertEquals(LoadShedTier.CRITICAL, pm.getActiveShedTier());
        assertTrue(tierChanges.contains(LoadShedTier.CRITICAL));
        assertEquals(PowerPriority.LOW.scaleForTier(LoadShedTier.CRITICAL), roller.lastAppliedScale, 1e-6);
        assertEquals(PowerPriority.CRITICAL.scaleForTier(LoadShedTier.CRITICAL), drive.lastAppliedScale, 1e-6);

        // Phase 3: Recovery holds for minShedHoldSeconds (1.0s) before dropping back to NORMAL
        roller.statorA = 2.0; roller.velRPS = 15.0;
        deploy2.statorA = -2.0; deploy1.statorA = 2.0; deploy2.posRots = -10.0;
        for (int i = 35; i < 65; i++) {
            sys.t = i * 0.02;
            sys.vbatt = 12.4;
            drive.supplyA = 5.0;
            drum.supplyA = 5.0;
            pm.periodic();
        }
        // After 0.6s (< 1.0s hold), still in CRITICAL
        assertEquals(LoadShedTier.CRITICAL, pm.getActiveShedTier());

        for (int i = 65; i < 100; i++) {
            sys.t = i * 0.02;
            sys.vbatt = 12.4;
            pm.periodic();
        }
        assertEquals(LoadShedTier.NORMAL, pm.getActiveShedTier());
        assertEquals(1.0, roller.lastAppliedScale, 1e-6);
    }

    @Test
    void canUtilizationWarningTriggersAlertAndEvent() {
        PowerPolicyConfig cfg = PowerPolicyConfig.defaults();
        MutableSystemState sys = new MutableSystemState();
        RecordingSink sink = new RecordingSink();
        PowerManager pm = new PowerManager(cfg, sys::read, sink);

        sys.canUtilPct = 88.0;
        sys.busOff = 1;
        pm.periodic();

        assertEquals(Boolean.TRUE, sink.activeAlerts.get("can_health"));
        assertTrue(sink.events.stream().anyMatch(e -> e.contains("CAN warning")));
    }
}
