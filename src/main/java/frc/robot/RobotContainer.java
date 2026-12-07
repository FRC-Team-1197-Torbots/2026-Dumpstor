// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.ShootCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerPolicyConfig;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.TorbotsSubsystems.Drum;
import frc.robot.subsystems.TorbotsSubsystems.Floor;
import frc.robot.subsystems.TorbotsSubsystems.Intake;
import frc.robot.subsystems.TorbotsSubsystems.Kicker;
import frc.robot.subsystems.Vision;
import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

public class RobotContainer {
    private final double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private final double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final PowerManager powerManager = new PowerManager(PowerPolicyConfig.defaults());

    private final CommandNiDsXboxController joystick = new CommandNiDsXboxController(0);
    private final CommandNiDsXboxController operatorJoystick = new CommandNiDsXboxController(1);

    private final Drum drum = new Drum();
    private final Intake intake = new Intake();
    private final Kicker kicker = new Kicker();
    private final Floor floor = new Floor();

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    @SuppressWarnings("unused")
    private final Vision vision = VisionConstants.kEnableVision ? new Vision(drivetrain) : null;

    // Dedicated teleop shoot instance (not shared with PathPlanner NamedCommands)
    private final ShootCommand teleopShoot = new ShootCommand(
        drum,
        floor,
        kicker,
        intake,
        ShooterConstants.LowShooterSpeed
    );

    private final Selectable<Command> autoChooser;

    public RobotContainer() {
        registerPowerManagement();

        // Register fresh, non-shared Named Commands for PathPlanner
        NamedCommands.registerCommand(
            "Shoot",
            Commands.defer(
                () -> new ShootCommand(
                    drum,
                    floor,
                    kicker,
                    intake,
                    ShooterConstants.LowShooterSpeed,
                    ShooterConstants.kAutoShootDurationSeconds
                ),
                Set.of(drum, floor, kicker, intake.getRollerSubsystem())
            )
        );
        NamedCommands.registerCommand("Toggle Intake", intake.toggleDeployCommand());
        NamedCommands.registerCommand("Deploy Intake", intake.deployIntakeCommand());
        NamedCommands.registerCommand("Retract Intake", intake.retractIntakeCommand());
        NamedCommands.registerCommand("Intake Game Piece", intake.intakeGamePieceCommand());

        // Setup PathPlanner before generating the chooser
        drivetrain.setupPathPlanner();

        configureBindings();

        autoChooser = AutoBuilder.buildAutoChooser();
        Tunables.publish("Auto/AutoSelection", autoChooser);
    }

    private void registerPowerManagement() {
        drivetrain.registerWithPowerManager(powerManager);
        drum.registerWithPowerManager(powerManager);
        intake.registerWithPowerManager(powerManager);
        kicker.registerWithPowerManager(powerManager);
        floor.registerWithPowerManager(powerManager);
    }

    public PowerManager getPowerManager() {
        return powerManager;
    }

    private void configureBindings() {
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(
                        -(Math.signum(joystick.getRightX()) * Math.pow(joystick.getRightX(), 2.0)) * MaxAngularRate
                    )
            )
        );

        // Continuous default command (avoids 50 Hz Commands.runOnce churn and sheds on brownout risk)
        drum.setDefaultCommand(drum.idleVelocityCommand());

        // Idle while the robot is disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // Zero intake deploy encoder on auto init since we must be in starting configuration
        RobotModeTriggers.autonomous().onTrue(
            Commands.runOnce(intake::zeroDeployEncoder).ignoringDisable(true)
        );

        // Reset the field-centric heading on Y button press (NI DS Button 4)
        joystick.y().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);

        // Manual override to zero the intake deploy encoder (NI DS Button 3 = X)
        joystick.x().onTrue(Commands.runOnce(intake::zeroDeployEncoder).ignoringDisable(true));

        // NI DS Button 6 = Right Bumper, Button 5 = Left Bumper
        joystick.rightBumper().whileTrue(intake.intakeGamePieceCommand());
        joystick.leftBumper().whileTrue(intake.ejectGamePieceCommand());

        // NI DS Button 1 = A Button (onTrue is proper for a runOnce toggle)
        joystick.a().onTrue(intake.toggleDeployCommand());

        joystick.rightTrigger(0.1f).whileTrue(
            teleopShoot.alongWith(drivetrain.applyRequest(() -> brake))
        );

        // Operator controls
        operatorJoystick.a().onTrue(intake.squareIntakeCommand());
        operatorJoystick.rightBumper().whileTrue(intake.operatorAgitateCommand());
        operatorJoystick.b().onTrue(intake.retractIntakeCommand());
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
