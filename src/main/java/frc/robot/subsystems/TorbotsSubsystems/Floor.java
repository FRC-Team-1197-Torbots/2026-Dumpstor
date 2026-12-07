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

public class Floor extends SubsystemBase {
    private final TalonFX floor1;
    private final TalonFX floor2;

    private final VoltageOut voltageRequest = new VoltageOut(0);

    public Floor() {
        floor1 = new TalonFX(ShooterConstants.CANFloor1, new CANBus(ShooterConstants.CANLOOP));
        floor2 = new TalonFX(ShooterConstants.CANFloor2, new CANBus(ShooterConstants.CANLOOP));

        TalonFXConfiguration commonConfig = new TalonFXConfiguration();
        commonConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        commonConfig.CurrentLimits.SupplyCurrentLimit = ShooterConstants.kFloorSupplyLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        commonConfig.CurrentLimits.SupplyCurrentLowerLimit = ShooterConstants.kFloorSupplyLowerLimitAmps;
        commonConfig.CurrentLimits.SupplyCurrentLowerTime = ShooterConstants.kFloorSupplyLowerTimeSec;
        commonConfig.CurrentLimits.StatorCurrentLimit = ShooterConstants.kFloorStatorLimitAmps;
        commonConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        applyConfigChecked(floor1, commonConfig, "Floor/F1");
        applyConfigChecked(floor2, commonConfig, "Floor/F2");

        floor2.setControl(new Follower(floor1.getDeviceID(), MotorAlignmentValue.Opposed));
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

    /** Registers Floor motors with {@link PowerManager}. */
    public void registerWithPowerManager(PowerManager powerManager) {
        CurrentLimitsConfigs baseLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(ShooterConstants.kFloorSupplyLimitAmps)
            .withSupplyCurrentLowerLimit(ShooterConstants.kFloorSupplyLowerLimitAmps)
            .withSupplyCurrentLowerTime(ShooterConstants.kFloorSupplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(ShooterConstants.kFloorStatorLimitAmps);

        powerManager.registerTalonFX("Floor", "Floor1", floor1, PowerPriority.MEDIUM, baseLimits, true);
        powerManager.registerTalonFX("Floor", "Floor2", floor2, PowerPriority.MEDIUM, baseLimits, true);
    }

    public void setVoltage(double volts) {
        floor1.setControl(voltageRequest.withOutput(volts));
    }

    public void stop() {
        floor1.stopMotor();
    }

    public Command runVoltageCommand(double volts) {
        return this.run(() -> setVoltage(volts)).finallyDo(interrupted -> stop());
    }

    /**
     * Feeds game pieces into the shooter/kicker.
     */
    public Command feedShooterCommand() {
        return runVoltageCommand(ShooterConstants.kFloorFeedVoltage);
    }

    /**
     * Reverses the floor to unjam game pieces.
     */
    public Command unjamCommand() {
        return runVoltageCommand(ShooterConstants.kFloorUnjamVoltage);
    }

    @Override
    public void periodic() {
        Telemetry.log("Floor/F1_StatorCurrent_A", floor1.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Floor/F2_StatorCurrent_A", floor2.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Floor/AppliedVoltage_V", floor1.getMotorVoltage().getValueAsDouble());
    }
}
