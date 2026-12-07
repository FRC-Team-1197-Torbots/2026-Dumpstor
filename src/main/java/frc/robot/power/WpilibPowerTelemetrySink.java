package frc.robot.power;

import com.ctre.phoenix6.SignalLogger;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.datalog.BooleanLogEntry;
import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.datalog.IntegerLogEntry;
import org.wpilib.datalog.StringLogEntry;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;

/**
 * Default WPILib 2027 + Phoenix 6 telemetry sink combining:
 * <ul>
 *   <li>{@link DataLog} high-resolution entries via {@link DataLogManager}</li>
 *   <li>Live dashboard publishing via {@link Telemetry}</li>
 *   <li>CTRE {@link SignalLogger} synchronization for {@code .hoot} logs</li>
 *   <li>Persistent WPILib {@link Alert}s</li>
 * </ul>
 */
public class WpilibPowerTelemetrySink implements PowerTelemetrySink {
    private final boolean useDataLog;
    private final boolean useTelemetry;
    private final boolean useSignalLogger;
    private DataLog dataLog;

    private final Map<String, DoubleLogEntry> doubleEntries = new HashMap<>();
    private final Map<String, IntegerLogEntry> integerEntries = new HashMap<>();
    private final Map<String, BooleanLogEntry> booleanEntries = new HashMap<>();
    private final Map<String, StringLogEntry> stringEntries = new HashMap<>();
    private final Map<String, Alert> alerts = new HashMap<>();

    public WpilibPowerTelemetrySink(boolean useDataLog, boolean useTelemetry, boolean useSignalLogger) {
        this.useDataLog = useDataLog;
        this.useTelemetry = useTelemetry;
        this.useSignalLogger = useSignalLogger;
        if (useDataLog) {
            DataLogManager.start();
            this.dataLog = DataLogManager.getLog();
        }
        if (useSignalLogger) {
            SignalLogger.enableAutoLogging(true);
            SignalLogger.start();
        }
    }

    @Override
    public void logDouble(String key, double value, boolean publishToDashboard) {
        double safe = Double.isFinite(value) ? value : 0.0;
        if (useDataLog && dataLog != null) {
            doubleEntries.computeIfAbsent(key, k -> new DoubleLogEntry(dataLog, k)).append(safe);
        }
        if (useTelemetry && publishToDashboard) {
            Telemetry.log(key, safe);
        }
    }

    @Override
    public void logLong(String key, long value, boolean publishToDashboard) {
        if (useDataLog && dataLog != null) {
            integerEntries.computeIfAbsent(key, k -> new IntegerLogEntry(dataLog, k)).append(value);
        }
        if (useTelemetry && publishToDashboard) {
            Telemetry.log(key, value);
        }
    }

    @Override
    public void logBoolean(String key, boolean value, boolean publishToDashboard) {
        if (useDataLog && dataLog != null) {
            booleanEntries.computeIfAbsent(key, k -> new BooleanLogEntry(dataLog, k)).append(value);
        }
        if (useTelemetry && publishToDashboard) {
            Telemetry.log(key, value);
        }
    }

    @Override
    public void logString(String key, String value, boolean publishToDashboard) {
        String safe = value == null ? "" : value;
        if (useDataLog && dataLog != null) {
            stringEntries.computeIfAbsent(key, k -> new StringLogEntry(dataLog, k)).append(safe);
        }
        if (useTelemetry && publishToDashboard) {
            Telemetry.log(key, safe);
        }
    }

    @Override
    public void logSignalDouble(String key, double value, String unit) {
        if (useSignalLogger) {
            SignalLogger.writeDouble(key, Double.isFinite(value) ? value : 0.0, unit);
        }
    }

    @Override
    public void logSignalString(String key, String value) {
        if (useSignalLogger) {
            SignalLogger.writeString(key, value == null ? "" : value);
        }
    }

    @Override
    public void logEvent(String message) {
        if (useDataLog) {
            DataLogManager.log("[PowerManager] " + message);
        }
        logString("Power/Events/LastEvent", message, useTelemetry);
    }

    @Override
    public void setAlert(String id, AlertLevel level, boolean active, String text) {
        Alert.Level wpilibLevel = switch (level) {
            case HIGH -> Alert.Level.HIGH;
            case MEDIUM -> Alert.Level.MEDIUM;
            case LOW -> Alert.Level.LOW;
        };
        Alert alert = alerts.computeIfAbsent(
            id,
            key -> new Alert("PowerManager", key, text, wpilibLevel)
        );
        if (active) {
            alert.setText(text);
        }
        alert.set(active);
    }
}
