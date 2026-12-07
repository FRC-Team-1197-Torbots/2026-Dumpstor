package frc.robot.power;

/**
 * Monitors a mechanically coupled motor pair for encoder skew or opposing-torque fighting
 * (e.g. dual rack-and-pinion deploy motors or opposed shooter drums).
 */
public final class PairedMotorWatch {
    private final String pairName;
    private final String motorKeyA;
    private final String motorKeyB;
    private final boolean sameMotionPolarity;
    private final double maxPositionSkewRots;
    private final double minFightCurrentAmps;
    private final double minFightDurationSeconds;

    private double fightElapsedSeconds = 0.0;
    private boolean fightActive = false;
    private double lastPositionSkewRots = 0.0;

    public PairedMotorWatch(
        String pairName,
        String motorKeyA,
        String motorKeyB,
        boolean sameMotionPolarity,
        double maxPositionSkewRots,
        double minFightCurrentAmps,
        double minFightDurationSeconds
    ) {
        this.pairName = pairName;
        this.motorKeyA = motorKeyA;
        this.motorKeyB = motorKeyB;
        this.sameMotionPolarity = sameMotionPolarity;
        this.maxPositionSkewRots = maxPositionSkewRots;
        this.minFightCurrentAmps = minFightCurrentAmps;
        this.minFightDurationSeconds = minFightDurationSeconds;
    }

    public String pairName() {
        return pairName;
    }

    public String motorKeyA() {
        return motorKeyA;
    }

    public String motorKeyB() {
        return motorKeyB;
    }

    public boolean isFightActive() {
        return fightActive;
    }

    public double lastPositionSkewRots() {
        return lastPositionSkewRots;
    }

    public boolean update(double dtSeconds, MotorPowerSample a, MotorPowerSample b) {
        if (a == null || b == null || !a.connected() || !b.connected()) {
            fightElapsedSeconds = 0.0;
            fightActive = false;
            lastPositionSkewRots = 0.0;
            return false;
        }

        double posB = sameMotionPolarity ? b.positionRots() : -b.positionRots();
        lastPositionSkewRots = Math.abs(a.positionRots() - posB);

        double curB = sameMotionPolarity ? b.statorCurrentAmps() : -b.statorCurrentAmps();
        boolean highMagnitude = Math.abs(a.statorCurrentAmps()) >= minFightCurrentAmps
            && Math.abs(b.statorCurrentAmps()) >= minFightCurrentAmps;

        // If same polarity, opposing signs mean motors are fighting each other
        boolean opposingTorque = highMagnitude && (a.statorCurrentAmps() * curB < 0.0);
        boolean skewed = maxPositionSkewRots > 0.0 && lastPositionSkewRots > maxPositionSkewRots;

        if (opposingTorque || (skewed && highMagnitude)) {
            fightElapsedSeconds += dtSeconds;
        } else {
            fightElapsedSeconds = Math.max(0.0, fightElapsedSeconds - 2.0 * dtSeconds);
        }

        fightActive = fightElapsedSeconds >= minFightDurationSeconds;
        return fightActive;
    }
}
