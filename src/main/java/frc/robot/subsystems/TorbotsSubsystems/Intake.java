package frc.robot.subsystems.TorbotsSubsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.IntakeConstants;
import frc.robot.power.LoadShedTier;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerPriority;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.telemetry.Telemetry;

/**
 * Intake subsystem managing rack-and-pinion deployment (this subsystem) and intake rollers
 * ({@link #getRollerSubsystem()}), so agitation and shooting never conflict or lack requirements.
 */
public class Intake extends SubsystemBase {
    private static final double NEUTRAL_MODE_CONFIG_TIMEOUT_SEC = 0.02;

    /** Dedicated subsystem token owning the intake roller motors cleanly. */
    private final class RollerSubsystem extends SubsystemBase {
        RollerSubsystem() {
            super("IntakeRollers");
        }
    }

    private final TalonFX deploy1;
    private final TalonFX deploy2;
    private final TalonFX roller1;
    private final TalonFX roller2;

    private final RollerSubsystem rollerSubsystem = new RollerSubsystem();

    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final PositionVoltage positionRequest = new PositionVoltage(0);

    private boolean isDeployed = false;
    private NeutralModeValue lastNeutralMode = NeutralModeValue.Brake;
    private volatile LoadShedTier activeShedTier = LoadShedTier.NORMAL;

    public Intake() {
        deploy1 = new TalonFX(IntakeConstants.Intake1, new CANBus(IntakeConstants.CANLOOP));
        deploy2 = new TalonFX(IntakeConstants.Intake2, new CANBus(IntakeConstants.CANLOOP));
        roller1 = new TalonFX(IntakeConstants.Roller1, new CANBus(IntakeConstants.CANLOOP));
        roller2 = new TalonFX(IntakeConstants.Roller2, new CANBus(IntakeConstants.CANLOOP));

        TalonFXConfiguration deployConfig = new TalonFXConfiguration();
        deployConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        deployConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        deployConfig.Slot0.kP = IntakeConstants.KP;
        deployConfig.Slot0.kI = 0.0;
        deployConfig.Slot0.kD = 0.0;
        deployConfig.Slot0.kS = 0.0;
        deployConfig.Slot0.kV = 0.0;
        deployConfig.Slot0.kG = 0.0;
        deployConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        deployConfig.CurrentLimits.SupplyCurrentLimit = IntakeConstants.kDeploySupplyLimitAmps;
        deployConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        deployConfig.CurrentLimits.SupplyCurrentLowerLimit = IntakeConstants.kDeploySupplyLowerLimitAmps;
        deployConfig.CurrentLimits.SupplyCurrentLowerTime = IntakeConstants.kDeploySupplyLowerTimeSec;
        deployConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.kDeployStatorLimitAmps;
        deployConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rollerConfig.CurrentLimits.SupplyCurrentLimit = IntakeConstants.kRollerSupplyLimitAmps;
        rollerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        rollerConfig.CurrentLimits.SupplyCurrentLowerLimit = IntakeConstants.kRollerSupplyLowerLimitAmps;
        rollerConfig.CurrentLimits.SupplyCurrentLowerTime = IntakeConstants.kRollerSupplyLowerTimeSec;
        rollerConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.kRollerStatorLimitAmps;
        rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        applyConfigChecked(deploy1, deployConfig, "Intake/Deploy1");
        applyConfigChecked(deploy2, deployConfig, "Intake/Deploy2");
        applyConfigChecked(roller1, rollerConfig, "Intake/Roller1");
        applyConfigChecked(roller2, rollerConfig, "Intake/Roller2");

        // Single-master Follower eliminates dual-PID rack fighting while preserving encoder telemetry on deploy2
        deploy2.setControl(new Follower(deploy1.getDeviceID(), MotorAlignmentValue.Opposed));
        roller2.setControl(new Follower(roller1.getDeviceID(), MotorAlignmentValue.Opposed));

        // Brake when disabled (placing robot down), Coast when enabled (rollback on collision)
        RobotModeTriggers.disabled().onTrue(
            Commands.runOnce(() -> setDeployNeutralMode(NeutralModeValue.Brake)).ignoringDisable(true)
        );
        RobotModeTriggers.disabled().onFalse(
            Commands.runOnce(() -> setDeployNeutralMode(NeutralModeValue.Coast)).ignoringDisable(true)
        );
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

    /** Returns the dedicated subsystem handle controlling the intake rollers. */
    public Subsystem getRollerSubsystem() {
        return rollerSubsystem;
    }

    /** Registers Intake deploy & roller motors and coupled skew monitoring with {@link PowerManager}. */
    public void registerWithPowerManager(PowerManager powerManager) {
        CurrentLimitsConfigs deployLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(IntakeConstants.kDeploySupplyLimitAmps)
            .withSupplyCurrentLowerLimit(IntakeConstants.kDeploySupplyLowerLimitAmps)
            .withSupplyCurrentLowerTime(IntakeConstants.kDeploySupplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(IntakeConstants.kDeployStatorLimitAmps);

        CurrentLimitsConfigs rollerLimits = new CurrentLimitsConfigs()
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(IntakeConstants.kRollerSupplyLimitAmps)
            .withSupplyCurrentLowerLimit(IntakeConstants.kRollerSupplyLowerLimitAmps)
            .withSupplyCurrentLowerTime(IntakeConstants.kRollerSupplyLowerTimeSec)
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(IntakeConstants.kRollerStatorLimitAmps);

        String d1Key = powerManager.registerTalonFX("IntakeDeploy", "Deploy1", deploy1, PowerPriority.MEDIUM, deployLimits, true);
        String d2Key = powerManager.registerTalonFX("IntakeDeploy", "Deploy2", deploy2, PowerPriority.MEDIUM, deployLimits, true);

        powerManager.registerTalonFX("IntakeRollers", "Roller1", roller1, PowerPriority.LOW, rollerLimits, true);
        powerManager.registerTalonFX("IntakeRollers", "Roller2", roller2, PowerPriority.LOW, rollerLimits, true);

        powerManager.registerPairedMotors(
            "Intake/DeployRack",
            d1Key,
            d2Key,
            false,
            IntakeConstants.kDeployMaxSkewRots,
            15.0,
            0.35
        );
        powerManager.registerLoadShedListener(tier -> activeShedTier = tier);
    }

    @Override
    public void periodic() {
        double pos1 = deploy1.getPosition().getValueAsDouble();
        double pos2 = -deploy2.getPosition().getValueAsDouble();
        Telemetry.log("Intake/Deploy1_Pos_Rots", pos1);
        Telemetry.log("Intake/Deploy2_Pos_Rots", pos2);
        Telemetry.log("Intake/DeploySkew_Rots", Math.abs(pos1 - pos2));
        Telemetry.log("Intake/IsDeployed", isDeployed);
        Telemetry.log("Intake/Deploy1_Stator_A", deploy1.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Intake/Deploy2_Stator_A", deploy2.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Intake/Roller1_Stator_A", roller1.getStatorCurrent().getValueAsDouble());
    }

    // ==========================================
    // DEPLOY CONTROL
    // ==========================================
    public double getDeployPosition() {
        return deploy1.getPosition().getValueAsDouble();
    }

    public void setDeployVoltage(double volts) {
        deploy1.setControl(voltageRequest.withOutput(volts));
    }

    public void setDeployPosition(double positionRots) {
        deploy1.setControl(positionRequest.withPosition(positionRots));
    }

    public void stopDeploy() {
        deploy1.stopMotor();
    }

    public Command runDeployCommand(double volts) {
        return this.run(() -> setDeployVoltage(volts)).finallyDo(interrupted -> stopDeploy());
    }

    public Command runDeployToPositionCommand(double positionRots) {
        return this.run(() -> setDeployPosition(positionRots));
    }

    /** Toggles the intake deploy between stowed (0.0 rots) and deployed (kDeployTargetRots). */
    public Command toggleDeployCommand() {
        return this.runOnce(() -> {
            isDeployed = !isDeployed;
            setDeployPosition(isDeployed ? IntakeConstants.kDeployTargetRots : 0.0);
        });
    }

    public Command deployIntakeCommand() {
        return Commands.parallel(
            this.runOnce(() -> {
                isDeployed = true;
                setDeployPosition(IntakeConstants.kDeployTargetRots);
            }),
            Commands.runOnce(
                () -> setRollerVoltage(IntakeConstants.kIntakeRollerVoltage),
                rollerSubsystem
            )
        );
    }

    public Command retractIntakeCommand() {
        return this.runOnce(() -> {
            isDeployed = false;
            setDeployPosition(0.0);
        });
    }

    /**
     * Moves the intake halfway in while held, and back out when released.
     * Requires the {@code Intake} deploy subsystem while leaving {@link #getRollerSubsystem()}
     * free so {@code ShootCommand} can run concurrently without conflict.
     */
    public Command operatorAgitateCommand() {
        return this.runEnd(
            () -> {
                isDeployed = true;
                setDeployPosition(IntakeConstants.kDeployTargetRots / 2.0);
            },
            () -> {
                isDeployed = true;
                setDeployPosition(IntakeConstants.kDeployTargetRots);
            }
        );
    }

    public void zeroDeployEncoder() {
        deploy1.setPosition(0.0);
        deploy2.setPosition(0.0);
    }

    /**
     * Drives both sides of the intake gently into the extended hard stop
     * to square the mechanism, then sets the encoders to the max extension.
     */
    public Command squareIntakeCommand() {
        return this.run(() -> setDeployVoltage(6.0))
            .withTimeout(0.75)
            .andThen(this.runOnce(() -> {
                deploy1.setPosition(IntakeConstants.kDeployTargetRots);
                deploy2.setPosition(-IntakeConstants.kDeployTargetRots);
                isDeployed = true;
                setDeployPosition(IntakeConstants.kDeployTargetRots);
            }));
    }

    public void setDeployNeutralMode(NeutralModeValue mode) {
        if (mode == lastNeutralMode) {
            return;
        }
        lastNeutralMode = mode;
        deploy1.configNeutralMode(mode, NEUTRAL_MODE_CONFIG_TIMEOUT_SEC);
        deploy2.configNeutralMode(mode, NEUTRAL_MODE_CONFIG_TIMEOUT_SEC);
    }

    // ==========================================
    // ROLLER CONTROL
    // ==========================================
    public void setRollerVoltage(double volts) {
        double effectiveVolts = activeShedTier == LoadShedTier.EMERGENCY ? 0.0 : volts;
        roller1.setControl(voltageRequest.withOutput(effectiveVolts));
    }

    public void stopRollers() {
        roller1.stopMotor();
    }

    public Command runRollersCommand(double volts) {
        return Commands.run(() -> setRollerVoltage(volts), rollerSubsystem)
            .finallyDo(interrupted -> stopRollers());
    }

    public Command intakeGamePieceCommand() {
        return runRollersCommand(IntakeConstants.kIntakeRollerVoltage);
    }

    public Command ejectGamePieceCommand() {
        return runRollersCommand(IntakeConstants.kEjectRollerVoltage);
    }

    public Command pulseIntakeCommand() {
        return Commands.sequence(
            runRollersCommand(IntakeConstants.kPulseReverseVoltage).withTimeout(0.2),
            Commands.waitSeconds(0.1),
            runRollersCommand(IntakeConstants.kPulseReverseVoltage).withTimeout(0.2),
            Commands.waitSeconds(0.1)
        ).repeatedly();
    }

    public Command slowIntakeCommand() {
        return runRollersCommand(IntakeConstants.kSlowIntakeVoltage);
    }
}
