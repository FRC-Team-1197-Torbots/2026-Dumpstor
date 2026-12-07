package frc.robot.power;

/**
 * Priority tiers used by {@link PowerManager} to scale motor current limits and shed
 * non-essential loads progressively before SystemCore browns out.
 */
public enum PowerPriority {
    /** Drivetrain traction & steering: scaled only in emergency brownout conditions. */
    CRITICAL(1.0, 1.0, 0.90, 0.75),

    /** Primary scoring/flywheel mechanisms: protected in normal/elevated, gently trimmed in critical. */
    HIGH(1.0, 0.95, 0.80, 0.65),

    /** Feeders, intake rollers, and secondary actuators: scaled early during sag. */
    MEDIUM(1.0, 0.85, 0.60, 0.40),

    /** Non-critical rollers, idle spin-up, heaters, or accessory loads: shed first. */
    LOW(1.0, 0.65, 0.35, 0.0);

    private final double normalScale;
    private final double elevatedScale;
    private final double criticalScale;
    private final double emergencyScale;

    PowerPriority(
        double normalScale,
        double elevatedScale,
        double criticalScale,
        double emergencyScale
    ) {
        this.normalScale = normalScale;
        this.elevatedScale = elevatedScale;
        this.criticalScale = criticalScale;
        this.emergencyScale = emergencyScale;
    }

    /** Returns the current-limit multiplier in [0.0, 1.0] for the given shed tier. */
    public double scaleForTier(LoadShedTier tier) {
        return switch (tier) {
            case NORMAL -> normalScale;
            case ELEVATED -> elevatedScale;
            case CRITICAL -> criticalScale;
            case EMERGENCY -> emergencyScale;
        };
    }
}
