package frc.robot.commands;

import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.TorbotsSubsystems.Drum;
import frc.robot.subsystems.TorbotsSubsystems.Floor;
import frc.robot.subsystems.TorbotsSubsystems.Intake;
import frc.robot.subsystems.TorbotsSubsystems.Kicker;
import org.wpilib.command2.Command;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

public class ShootCommand extends Command {
    private static final double RPS_TOLERANCE = 2.0;

    private final Drum drum;
    private final Floor floor;
    private final Kicker kicker;
    private final Intake intake;
    private final double targetRPS;
    private final double timeoutSeconds;

    private boolean isShooting = false;
    private final Timer timeoutTimer = new Timer();

    /** Teleop constructor (runs until canceled). */
    public ShootCommand(Drum drum, Floor floor, Kicker kicker, Intake intake, double targetRPS) {
        this(drum, floor, kicker, intake, targetRPS, 0.0);
    }

    /**
     * Constructs a ShootCommand with an optional finite duration (seconds).
     * Pass {@code <= 0} to run continuously until canceled.
     */
    public ShootCommand(
        Drum drum,
        Floor floor,
        Kicker kicker,
        Intake intake,
        double targetRPS,
        double timeoutSeconds
    ) {
        this.drum = drum;
        this.floor = floor;
        this.kicker = kicker;
        this.intake = intake;
        this.targetRPS = targetRPS;
        this.timeoutSeconds = timeoutSeconds;

        // Claim only intake rollers so operator deploy agitation can run concurrently without conflict
        addRequirements(drum, floor, kicker, intake.getRollerSubsystem());
    }

    @Override
    public void initialize() {
        isShooting = false;
        timeoutTimer.restart();
        drum.setVelocityRPS(targetRPS);
        floor.stop();
        kicker.stop();
        intake.stopRollers();
    }

    @Override
    public void execute() {
        double measuredRPS = drum.getVelocityRPS();
        boolean atSpeed = Math.abs(measuredRPS - targetRPS) <= RPS_TOLERANCE;

        Telemetry.log("Shooter/IsShooting", isShooting);
        Telemetry.log("Shooter/TargetRPS", targetRPS);
        Telemetry.log("Shooter/MeasuredRPS", measuredRPS);
        Telemetry.log("Shooter/AtTargetSpeed", atSpeed);

        if (!isShooting && (atSpeed || timeoutTimer.hasElapsed(ShooterConstants.kSpinupFallbackTimeoutSeconds))) {
            isShooting = true;
        }

        if (isShooting) {
            floor.setVoltage(ShooterConstants.kFloorFeedVoltage);
            kicker.setVoltage(ShooterConstants.kKickerFeedVoltage);
            intake.setRollerVoltage(IntakeConstants.kIntakeRollerVoltage);
        }
    }

    @Override
    public void end(boolean interrupted) {
        floor.stop();
        kicker.stop();
        intake.stopRollers();
        // Do not force intake deploy position on end; respect operator retract/agitate state.
    }

    @Override
    public boolean isFinished() {
        return timeoutSeconds > 0.0 && timeoutTimer.hasElapsed(timeoutSeconds);
    }
}
