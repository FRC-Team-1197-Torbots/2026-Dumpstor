package frc.robot.subsystems.TorbotsSubsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.ShooterConstants;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerPriority;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.telemetry.Telemetry;

public class Kicker extends SubsystemBase {
    private final TalonFX kicker1;
    private final TalonFX kicker2;

    private final VoltageOut voltageRequest = new VoltageOut(0);

    public Kicker() {
        kicker1 = new TalonFX(ShooterConstants.CANKick1, new CANBus(ShooterConstants.CANLOOP));
        kicker2 = new TalonFX(ShooterConstants.CANKick2, new CANBus(ShooterConstants.CANLOOP));

        TalonFXConfiguration commonConfig = new TalonFXConfiguration();
        commonConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        commonConfig.CurrentLimits.SupplyCurrentLimit = ShooterConstants.kKickerSupplyLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        commonConfig.CurrentLimits.SupplyCurrentLowerLimit = ShooterConstants.kKickerSupplyLowerLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLowerTime = ShooterConstants.kKickerSupplyLowerTimeSec;
        commonConfig.CurrentLimits.StatorCurrentLimit = ShooterConstants.kKickerStatorLimitAmps;
        commonConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        applyConfigChecked(kicker1, commonConfig, "Kicker/K1");
        applyConfigChecked(kicker2, commonConfig, "Kicker/K2");

        kicker2.setControl(new Follower(kicker1.getDeviceID(), MotorAlignmentValue.Opposed));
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

    /** Registers Kicker motors with {@link PowerManager}. */
    public void registerWithPowerManager(PowerManager powerManager) {
        CurrentLimitsConfigs baseLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(ShooterConstants.kKickerSupplyLimitAmps)
            .withSupplyCurrentLowerLimit(ShooterConstants.kKickerSupplyLowerLimitAmps)
            .withSupplyCurrentLowerTime(ShooterConstants.kKickerSupplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(ShooterConstants.kKickerStatorLimitAmps);

        powerManager.registerTalonFX("Kicker", "Kicker1", kicker1, PowerPriority.MEDIUM, baseLimits, true);
        powerManager.registerTalonFX("Kicker", "Kicker2", kicker2, PowerPriority.MEDIUM, baseLimits, true);
    }

    @Override
    public void periodic() {
        Telemetry.log("Kicker/K1_StatorCurrent_A", kicker1.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Kicker/K2_StatorCurrent_A", kicker2.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Kicker/AppliedVoltage_V", kicker1.getMotorVoltage().getValueAsDouble());
    }

    public void setVoltage(double volts) {
        kicker1.setControl(voltageRequest.withOutput(volts));
    }

    public void stop() {
        kicker1.stopMotor();
    }

    public Command runVoltageCommand(double volts) {
        return this.run(() -> setVoltage(volts)).finallyDo(interrupted -> stop());
    }

    /**
     * Feeds game pieces into the main shooter flywheels.
     * This usually needs to be fast (8-12V) so the game piece doesn't lose momentum.
     */
    public Command feedShooterCommand() {
        return runVoltageCommand(ShooterConstants.kKickerFeedVoltage);
    }

    /**
     * Reverses the kicker to unjam game pieces.
     */
    public Command unjamCommand() {
        return runVoltageCommand(ShooterConstants.kKickerUnjamVoltage);
    }
}
