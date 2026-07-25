// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Intake extends SubsystemBase {
    public enum Substate {
        STOW,
        OFF,
        ON,
        RAMP,
        OSCILLATE,
        UNJAM
    }

    public enum Position {
        STOW(2.6),
        RAMP(7),
        DEPLOY(10.5);

        public final double value;

        Position(double value) {
            this.value = value;
        }
    }

    private TalonFX pivotMotor, topRollerMotor, bottomRollerMotor;
    double rpmgetter;
    double RotationsPerSecond;
    private Substate substate;
    private MotionMagicVoltage positionRequest;
    private VoltageOut voltageRequest;
    private double setpoint;
    private final Timer oscTimer = new Timer(); // phase clock for OSCILLATE
    double targetRPM = 200;
    public static final double pivotSupplyCurrentLimit = 40;
    public static final double pivotStatorCurrentLimit = 70;
    public static final double rollerSupplyCurrentLimit = 30;
    public static final double rollerStatorCurrentLimit = 60;

    public Intake(int pivotMotorID, int topRollerMotorID, int bottomRollerMotorID) {
        pivotMotor = new TalonFX(pivotMotorID);
        topRollerMotor = new TalonFX(topRollerMotorID);
        bottomRollerMotor = new TalonFX(bottomRollerMotorID);

        substate = Substate.STOW;
        positionRequest = new MotionMagicVoltage(0);
        voltageRequest = new VoltageOut(0);

        configureMotors();
    }

    private void configureMotors() {
        TalonFXConfiguration pivotMotorConfig = new TalonFXConfiguration();
        pivotMotorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        pivotMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        
        pivotMotorConfig.Slot0.kP = 20;
        pivotMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 200;
        pivotMotorConfig.MotionMagic.MotionMagicAcceleration = 200;
        pivotMotorConfig.CurrentLimits
            .withSupplyCurrentLimit(Constants.Intake.pivotSupplyCurrentLimit)
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimit(Constants.Intake.pivotStatorCurrentLimit)
            .withStatorCurrentLimitEnable(true);

        pivotMotor.getConfigurator().apply(pivotMotorConfig);
            TalonFXConfiguration rollerMotorConfig = new TalonFXConfiguration();
        rollerMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rollerMotorConfig.CurrentLimits
            .withSupplyCurrentLimit(Constants.Intake.rollerSupplyCurrentLimit)
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimit(Constants.Intake.rollerStatorCurrentLimit)
            .withStatorCurrentLimitEnable(true);

        topRollerMotor.getConfigurator().apply(rollerMotorConfig);
        bottomRollerMotor.getConfigurator().apply(rollerMotorConfig);
    }

    public double getPosition() {
        return pivotMotor.getPosition().getValueAsDouble();
    }

    public boolean atPosition(Position position) {
        return MathUtil.isNear(position.value, getPosition(), Constants.Intake.tolerance);
    }

    public void requestPosition(Position position) {
        requestPosition(position.value);
    }

    public void requestPosition(double value) {
        setpoint = value;
        pivotMotor.setControl(positionRequest.withPosition(value));
    }

    public void requestPercent(double percent) {
        topRollerMotor.setControl(voltageRequest.withOutput(percent * 12));
        bottomRollerMotor.setControl(voltageRequest.withOutput(percent * 12));
    }
    public double[] getAppliedVoltage() {
    return new double[] {topRollerMotor.getMotorVoltage().getValueAsDouble(), bottomRollerMotor.getMotorVoltage().getValueAsDouble()};
}
    /*public void testBench() {
        double rpmgetter = topRollerMotor.getVelocity().getValueAsDouble();
        Logger.recordOutput("current RPM intake", rpmgetter);
        double RotationsPerSecond = rpmgetter / 60;
        Logger.recordOutput("current RPS intake", RotationsPerSecond);
        
    }
    public void increaseRPM() {
    targetRPM += 50;
}

public void decreaseRPM() {
    targetRPM -= 50;
}

public void increaseCurrentLimit() {
    pivotStatorCurrentLimit += 10;
}

public void decreaseCurrentLimit() {
    pivotStatorCurrentLimit -= 10;
}

public double getTargetRPM() {
    return targetRPM;
}
/* */
    public Command setSubstateCmd(Substate substate) {
        return Commands.runOnce(() -> {
            this.substate = substate;
            if (substate == Substate.OSCILLATE) oscTimer.restart(); // start sweep at center
        });
    }
    
    @Override
    public void periodic() {
        switch (substate) {
            case STOW:
                requestPosition(Position.STOW);
                requestPercent(0);
                break;
                
            case OFF:
                requestPosition(Position.DEPLOY);
                requestPercent(0);
                break;
                
            case ON:
                requestPosition(Position.DEPLOY);
                requestPercent(1);
                break;

            case RAMP:
                requestPosition(Position.RAMP);
                requestPercent(0.5);
                break;

            case OSCILLATE:
                // Sweep the pivot up/down around the ramp position to agitate cargo.
                double phase = 2 * Math.PI * oscTimer.get() / Constants.Intake.oscPeriod;
                double pos = Constants.Intake.oscCenter
                    + Constants.Intake.oscAmplitude * Math.sin(phase);
                requestPosition(pos);
                requestPercent(Constants.Intake.oscRollerPercent);
                break;

            case UNJAM:
                requestPosition(Position.DEPLOY);
                requestPercent(-1);
                break;
        
            default:
                break;
        }

        Logger.recordOutput("Intake/Setpoint", setpoint);
        Logger.recordOutput("Intake/CurrentPosition", getPosition());
    }
}