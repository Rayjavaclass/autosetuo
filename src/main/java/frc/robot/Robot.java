// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Intake;

public class Robot extends LoggedRobot {
    private RobotContainer container;
    private Command autonomousCommand;
    private Intake intake;
    private double rpmgetter;
    private double targetRPM;
    private double RotationsPerSecond;

    public Robot() {
        Logger.recordMetadata("ProjectName", "2854-Comp2026");
        Logger.addDataReceiver(new NT4Publisher());
        Logger.start();
        
        container = new RobotContainer();
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        container.periodic();

        // Return to non-RT thread priority (do not modify the first argument)
        // Threads.setCurrentThreadPriority(false, 10);

        // Log current shift name and time remaining in the current shift
        double matchTime = DriverStation.getMatchTime();
        String shiftName;
        double shiftTimeRemaining;
        if (DriverStation.isAutonomous()) {
        shiftName = "AUTO";
        shiftTimeRemaining = matchTime;
        } else if (DriverStation.isTeleop()) {
        if (matchTime > 130) {
            shiftName = "TRANSITION";
            shiftTimeRemaining = matchTime - 130;
        } else if (matchTime > 105) {
            shiftName = "SHIFT_1";
            shiftTimeRemaining = matchTime - 105;
        } else if (matchTime > 80) {
            shiftName = "SHIFT_2";
            shiftTimeRemaining = matchTime - 80;
        } else if (matchTime > 55) {
            shiftName = "SHIFT_3";
            shiftTimeRemaining = matchTime - 55;
        } else if (matchTime > 30) {
            shiftName = "SHIFT_4";
            shiftTimeRemaining = matchTime - 30;
        } else {
            shiftName = "END_GAME";
            shiftTimeRemaining = matchTime;
        }
        } else {
        shiftName = "DISABLED";
        shiftTimeRemaining = matchTime;
        }
        Logger.recordOutput("Match/CurrentShift", shiftName);
        Logger.recordOutput("Match/ShiftTimeRemaining", String.format("%.1f", shiftTimeRemaining));

        Logger.recordOutput("ACTIVE", RobotContainer.isHubActive(matchTime));
    }

    @Override
    public void autonomousInit() {
        CommandScheduler.getInstance().cancelAll();
        container.reinitStateMachine(); // cancelAll() above killed the FSM loop; re-arm it before the auto runs
        autonomousCommand = container.getAutonomousCommand();

        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
            Logger.recordOutput("Autonomous/Command", autonomousCommand.getName());
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}
}