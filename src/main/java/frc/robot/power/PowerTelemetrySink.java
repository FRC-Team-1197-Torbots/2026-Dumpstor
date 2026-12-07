package frc.robot.power;

/**
 * Output sink for {@link PowerManager} structured logging (DataLog, NetworkTables Telemetry,
 * SignalLogger, and DriverStation alerts). Abstracted for clean unit testing.
 */
public interface PowerTelemetrySink {
    void logDouble(String key, double value, boolean publishToDashboard);

    void logLong(String key, long value, boolean publishToDashboard);

    void logBoolean(String key, boolean value, boolean publishToDashboard);

    void logString(String key, String value, boolean publishToDashboard);

    void logSignalDouble(String key, double value, String unit);

    void logSignalString(String key, String value);

    void logEvent(String message);

    void setAlert(String id, AlertLevel level, boolean active, String text);

    enum AlertLevel {
        LOW,
        MEDIUM,
        HIGH
    }
}
