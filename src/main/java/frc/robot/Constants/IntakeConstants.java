package frc.robot.Constants;

// Rack and roller
public class IntakeConstants {
    public final static String CANLOOP = "can_s4";

    public final static int Intake1 = 35;
    public final static int Intake2 = 36;

    public final static int Roller1 = 37;
    public final static int Roller2 = 38;

    // FRC "Touch it, own it" principle: surface speed should be 2x-3x drivetrain speed.
    // Assuming a 2-inch roller on a Falcon/Kraken, 8V to 10V typically achieves this.
    public final static double kIntakeRollerVoltage = -9.0;
    public final static double kEjectRollerVoltage = 6.0;
    public final static double kSlowIntakeVoltage = -4.0;
    public final static double kPulseReverseVoltage = 10.0;

    public final static double KP = 1.2;

    // Coordinated current limits for Intake deploy (2x) and rollers (2x)
    public final static double kDeploySupplyLimitAmps = 25.0;
    public final static double kDeploySupplyLowerLimitAmps = 12.0;
    public final static double kDeploySupplyLowerTimeSec = 0.4;
    public final static double kDeployStatorLimitAmps = 30.0;
    public final static double kDeployMaxSkewRots = 1.0;

    public final static double kRollerSupplyLimitAmps = 30.0;
    public final static double kRollerSupplyLowerLimitAmps = 18.0;
    public final static double kRollerSupplyLowerTimeSec = 0.5;
    public final static double kRollerStatorLimitAmps = 40.0;

    // Deploy rotations
    public final static double kDeployTargetRots = 12.75;
}
