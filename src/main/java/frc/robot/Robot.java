// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.SignalLogger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.Telemetry;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        // Start WPILib DataLogManager & CTRE SignalLogger before constructing subsystems
        DataLogManager.start();
        DataLogManager.logNetworkTables(true);
        DataLogManager.logConsoleOutput(true);
        SignalLogger.enableAutoLogging(true);
        SignalLogger.start();

        m_robotContainer = new RobotContainer();
        logModeTransition("BOOT");
    }

    private static void logModeTransition(String mode) {
        DataLogManager.log("Robot mode -> " + mode);
        Telemetry.log("Robot/Mode", mode);
        SignalLogger.writeString("Robot/Mode", mode);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        m_robotContainer.getPowerManager().periodic();
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {
        logModeTransition("DISABLED");
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        logModeTransition("AUTONOMOUS");
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        logModeTransition("TELEOP");
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void simulationPeriodic() {}
}
