// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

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
        //Logger.recordOutput("Intake current state", intake.getAppliedVoltage());
        //Logger.recordOutput("current RPM intake", rpmgetter);
        //Logger.recordOutput("current RPS intake", RotationsPerSecond);
    }

    @Override
    public void autonomousInit() {
        CommandScheduler.getInstance().cancelAll();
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