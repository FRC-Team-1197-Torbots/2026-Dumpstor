package frc.robot.subsystems.TorbotsSubsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.ShooterConstants;
import frc.robot.power.LoadShedTier;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerPriority;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.telemetry.Telemetry;

public class Drum extends SubsystemBase {

    private final TalonFX Right1; // Single Master
    private final TalonFX Right2;
    private final TalonFX Left1;
    private final TalonFX Left2;

    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0);

    private double testKS = 0.0;
    private double targetRPS = 0.0;
    private volatile LoadShedTier activeShedTier = LoadShedTier.NORMAL;

    public Drum() {
        Right1 = new TalonFX(ShooterConstants.CANDrumRight1, new CANBus(ShooterConstants.CANLOOP));
        Right2 = new TalonFX(ShooterConstants.CANDrumRight2, new CANBus(ShooterConstants.CANLOOP));
        Left1 = new TalonFX(ShooterConstants.CANDrumLeft1, new CANBus(ShooterConstants.CANLOOP));
        Left2 = new TalonFX(ShooterConstants.CANDrumLeft2, new CANBus(ShooterConstants.CANLOOP));

        TalonFXConfiguration commonConfig = new TalonFXConfiguration();
        commonConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // Calibrated flywheel feedforward + feedback gains (fixes legacy 7.5V kS / 0.0 kV power drain)
        commonConfig.Slot0.kS = ShooterConstants.kDrumKS;
        commonConfig.Slot0.kV = ShooterConstants.kDrumKV;
        commonConfig.Slot0.kP = ShooterConstants.kDrumKP;
        commonConfig.Slot0.kD = ShooterConstants.kDrumKD;

        commonConfig.CurrentLimits.SupplyCurrentLimit = ShooterConstants.kDrumSupplyLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        commonConfig.CurrentLimits.SupplyCurrentLowerLimit = ShooterConstants.kDrumSupplyLowerLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLowerTime = ShooterConstants.kDrumSupplyLowerTimeSec;

        commonConfig.CurrentLimits.StatorCurrentLimit = ShooterConstants.kDrumStatorLimitAmps;
        commonConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        applyConfigChecked(Right1, commonConfig, "Drum/Right1");
        applyConfigChecked(Right2, commonConfig, "Drum/Right2");
        applyConfigChecked(Left1, commonConfig, "Drum/Left1");
        applyConfigChecked(Left2, commonConfig, "Drum/Left2");

        // Configure followers to track Right1
        Right2.setControl(new Follower(Right1.getDeviceID(), MotorAlignmentValue.Aligned));
        Left1.setControl(new Follower(Right1.getDeviceID(), MotorAlignmentValue.Opposed));
        Left2.setControl(new Follower(Right1.getDeviceID(), MotorAlignmentValue.Opposed));
    }

    private static void applyConfigChecked(TalonFX motor, TalonFXConfiguration config, String label) {
        StatusCode code = motor.getConfigurator().apply(config);
        if (!code.isOK()) {
            DriverStationErrors.reportWarning(
                "Failed to configure " + label + " (ID " + motor.getDeviceID() + "): " + code,
                false
            );
        }
    }

    /** Registers all 4 Drum motors and load-shedding listener with the portable {@link PowerManager}. */
    public void registerWithPowerManager(PowerManager powerManager) {
        CurrentLimitsConfigs baseLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(ShooterConstants.kDrumSupplyLimitAmps)
            .withSupplyCurrentLowerLimit(ShooterConstants.kDrumSupplyLowerLimitAmps)
            .withSupplyCurrentLowerTime(ShooterConstants.kDrumSupplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(ShooterConstants.kDrumStatorLimitAmps);

        String r1Key = powerManager.registerTalonFX("Drum", "Right1", Right1, PowerPriority.HIGH, baseLimits, true);
        powerManager.registerTalonFX("Drum", "Right2", Right2, PowerPriority.HIGH, baseLimits, true);
        String l1Key = powerManager.registerTalonFX("Drum", "Left1", Left1, PowerPriority.HIGH, baseLimits, true);
        powerManager.registerTalonFX("Drum", "Left2", Left2, PowerPriority.HIGH, baseLimits, true);

        powerManager.registerPairedMotors(
            "Drum/RightVsLeft",
            r1Key,
            l1Key,
            false,
            0.0, // Flywheels are not position-locked, monitor only opposing torque fight
            20.0,
            0.35
        );
        powerManager.registerLoadShedListener(tier -> activeShedTier = tier);
    }

    @Override
    public void periodic() {
        Telemetry.log("Drum/Velocity_RPS", getVelocityRPS());
        Telemetry.log("Drum/Target_RPS", targetRPS);
        Telemetry.log("Drum/MotorVoltage_V", getMotorVoltage());
        Telemetry.log("Drum/R1_Stator_A", Right1.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Drum/R2_Stator_A", Right2.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Drum/L1_Stator_A", Left1.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Drum/L2_Stator_A", Left2.getStatorCurrent().getValueAsDouble());
    }

    /** Directly commands output voltage to the master motor. */
    public void setVoltage(double volts) {
        targetRPS = 0.0;
        Right1.setControl(voltageRequest.withOutput(volts));
    }

    /** Commands closed-loop velocity in Rotations Per Second (RPS). */
    public void setVelocityRPS(double targetRPS) {
        this.targetRPS = targetRPS;
        if (targetRPS <= 0.0) {
            Right1.stopMotor();
        } else {
            Right1.setControl(velocityRequest.withVelocity(targetRPS));
        }
    }

    /**
     * Continuous default command for idle flywheel spin-up without 50 Hz {@code runOnce} churn.
     * Automatically sheds idle spin-up during {@link LoadShedTier#CRITICAL} or {@link LoadShedTier#EMERGENCY}.
     */
    public Command idleVelocityCommand() {
        return this.run(() -> {
            if (activeShedTier.isAtLeast(LoadShedTier.CRITICAL)) {
                stop();
            } else {
                setVelocityRPS(ShooterConstants.IdleShooterSpeed);
            }
        }).withName("DrumIdle");
    }

    public double getVelocityRPS() {
        return Right1.getVelocity().getValueAsDouble();
    }

    public double getMotorVoltage() {
        return Right1.getMotorVoltage().getValueAsDouble();
    }

    public void stop() {
        targetRPS = 0.0;
        Right1.stopMotor();
    }

    // ==========================================
    // UTILITY TUNING COMMANDS & CALCULATIONS
    // ==========================================

    /**
     * Slowly ramps open-loop voltage by 0.1V/sec (0.002V per 20ms cycle).
     * Resets ramp to 0V on command start.
     */
    public Command findKSCommand() {
        return this.runOnce(() -> testKS = 0.0)
            .andThen(this.run(() -> {
                double nextVolt = testKS + 0.002;
                setVoltage(nextVolt);
                testKS = nextVolt;
            }))
            .finallyDo(interrupted -> stop());
    }

    /**
     * Runs drum at a target test voltage (e.g., 8.0V - 10.0V).
     * Once drum hits top speed, pass the steady-state RPS to computeKV().
     */
    public Command runVoltageCharacterization(double testVolts) {
        return this.run(() -> setVoltage(testVolts))
            .finallyDo(interrupted -> stop());
    }

    /**
     * Calculates kV in Volts per RPS.
     * Formula: kV = (AppliedVolts - kS) / MeasuredRPS
     */
    public static double computeKV(double appliedVolts, double steadyStateRPS, double measuredKS) {
        if (steadyStateRPS <= 0.01) {
            return 0.0;
        }
        return (appliedVolts - measuredKS) / steadyStateRPS;
    }
}
