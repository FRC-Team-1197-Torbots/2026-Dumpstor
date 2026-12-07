package frc.robot.power;

/**
 * Progressive power-budget and brownout protection states.
 */
public enum LoadShedTier {
    /** Battery & total supply draw are within nominal limits (100% limits). */
    NORMAL(0),

    /** Elevated draw or early voltage sag; low/medium loads trimmed. */
    ELEVATED(1),

    /** High brownout risk; non-critical loads aggressively throttled/shed. */
    CRITICAL(2),

    /** Imminent or active brownout; non-essential loads shed and drivetrain trimmed. */
    EMERGENCY(3);

    private final int severity;

    LoadShedTier(int severity) {
        this.severity = severity;
    }

    public int severity() {
        return severity;
    }

    public boolean isAtLeast(LoadShedTier other) {
        return this.severity >= other.severity;
    }
}
