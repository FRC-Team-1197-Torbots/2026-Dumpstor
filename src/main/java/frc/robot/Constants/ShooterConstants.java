package frc.robot.Constants;

// Shooter contains drum, kicker, and floor mechanisms
public class ShooterConstants {
    public final static String CANLOOP = "can_s1";

    public final static int CANDrumRight1 = 1;
    public final static int CANDrumRight2 = 2;
    public final static int CANDrumLeft1 = 3;
    public final static int CANDrumLeft2 = 4;

    // Calibrated Kraken X60 flywheel VelocityVoltage defaults (replacing legacy 7.5V kS / 0.0 kV)
    public final static double kDrumKS = 0.25;
    public final static double kDrumKV = 0.12;
    public final static double kDrumKP = 0.25;
    public final static double kDrumKD = 0.0;

    // Coordinated current limits for 4x Drum motors
    public final static double kDrumSupplyLimitAmps = 35.0;
    public final static double kDrumSupplyLowerLimitAmps = 22.0;
    public final static double kDrumSupplyLowerTimeSec = 0.8;
    public final static double kDrumStatorLimitAmps = 45.0;

    public final static int CANRange1 = 30; // in the main line
    public final static int CANRange2 = 31; // in the hopper

    public final static int CANKick1 = 5;
    public final static int CANKick2 = 6;

    public final static int CANFloor1 = 7;
    public final static int CANFloor2 = 8;

    public final static double kKickerSupplyLimitAmps = 30.0;
    public final static double kKickerSupplyLowerLimitAmps = 18.0;
    public final static double kKickerSupplyLowerTimeSec = 0.5;
    public final static double kKickerStatorLimitAmps = 45.0;

    public final static double kFloorSupplyLimitAmps = 20.0;
    public final static double kFloorSupplyLowerLimitAmps = 12.0;
    public final static double kFloorSupplyLowerTimeSec = 0.5;
    public final static double kFloorStatorLimitAmps = 20.0;

    // Floor/Hopper speeds
    // Feed speed should be fast enough to prevent gaps between game pieces
    // but not so fast it overwhelms the kicker/shooter.
    public final static double kFloorFeedVoltage = 4.0;
    public final static double kFloorUnjamVoltage = -6.0;

    // Kicker speeds
    // The kicker accelerates the game piece into the main flywheels.
    // It should be fast to maintain shot velocity, usually 8V-12V.
    public final static double kKickerFeedVoltage = -7.5;
    public final static double kKickerUnjamVoltage = 9.0;

    public final static double IdleShooterSpeed = 3000.0 / 60.0;
    public final static double LowShooterSpeed = 4000.0 / 60.0;
    public final static double MaxShooterSpeed = 4800.0 / 60.0;

    // ShootCommand timing
    public final static double kSpinupFallbackTimeoutSeconds = 1.25;
    public final static double kAutoShootDurationSeconds = 3.5;
}
