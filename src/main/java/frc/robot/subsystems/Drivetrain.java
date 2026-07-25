// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleSupplier;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Constants;
import frc.robot.ShotCalculator;

public class Drivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Subsystem {
    public enum Substate {
        DRIVE,
        SNAKE,
        TRUEIDLE,
        AIM,
        TRENCH_AND_BUMP
    }

    private static final double kSimLoopPeriod = 0.005; // 5 ms

    private PIDController headingPID;
    private Field2d field;

    private Substate substate;
    private SwerveRequest.FieldCentric fcRequest;
    private SwerveRequest.RobotCentric rcRequest;

    private Notifier simNotifier = null;
    private double lastSimTime;

    // Field-centric "forward" for each alliance. Blue faces +X; red is rotated 180.
    private static final Rotation2d kBluePerspective = Rotation2d.kZero;
    private static final Rotation2d kRedPerspective = Rotation2d.k180deg;
    private boolean hasAppliedOperatorPerspective = false;

    public Drivetrain(SwerveDrivetrainConstants drivetrainConfig, double odomFrequency, SwerveModuleConstants<?, ?, ?>... moduleConfigs) {
        super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConfig, odomFrequency, moduleConfigs);

        headingPID = new PIDController(Constants.Drivetrain.headingP, Constants.Drivetrain.headingI, Constants.Drivetrain.headingD);
        headingPID.enableContinuousInput(-Math.PI, Math.PI);

        substate = Substate.DRIVE;
        fcRequest = new SwerveRequest.FieldCentric()
            .withDeadband(Constants.Drivetrain.maxSpeed * Constants.deadband)
            .withRotationalDeadband(Constants.Drivetrain.maxAngularSpeed * Constants.deadband);
        rcRequest = new SwerveRequest.RobotCentric();

        configureAutoBuilder();

        field = new Field2d();
        SmartDashboard.putData("Field", field);

        // NOTE: Utils.isSimulation() (CTRE) is used here rather than
        // RobotBase.isSimulation() (WPILib) -- this matches CTRE's own
        // generated swerve template exactly.
        if (Utils.isSimulation()) {
            System.out.println("[Drivetrain] Simulation detected -- starting CTRE sim thread.");
            startSimThread();
        } else {
            System.out.println("[Drivetrain] Running on real hardware -- sim thread not started.");
        }
    }

    private void configureAutoBuilder() {
        try {
            AutoBuilder.configure(
                this::getEstimatedPose,
                this::resetPose,
                this::getSpeeds,
                (speeds, feedforwards) -> requestSpeeds(speeds),
                new PPHolonomicDriveController(
                    new PIDConstants(5, 0, 0),
                    new PIDConstants(5, 0, 0)
                ),
                RobotConfig.fromGUISettings(),
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this
            );
            System.out.println("[Drivetrain] AutoBuilder configured successfully.");
        } catch (IOException | ParseException e) {
            e.printStackTrace();
            DriverStation.reportError("PathPlanner AutoBuilder failed to configure: " + e.getMessage(), false);
        }
    }

    /**
     * Spins up a background thread that periodically pushes simulated
     * physics state into the Talon FX / CANcoder / Pigeon2 sim state.
     * Without this, every device's CAN signals stay stale in simulation
     * and odometry never updates.
     */
    private void startSimThread() {
        lastSimTime = Utils.getCurrentTimeSeconds();

        simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - lastSimTime;
            lastSimTime = currentTime;

            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        simNotifier.startPeriodic(kSimLoopPeriod);
    }

    public Substate getSubstate() {
        return substate;
    }

    public Pose2d getEstimatedPose() {
        return getState().Pose;
    }

    public Rotation2d getHeading() {
        return getState().RawHeading;
    }

    public ChassisSpeeds getSpeeds() {
        return getState().Speeds;
    }

    public Translation2d getDisplacement() {
        return getEstimatedPose().getTranslation();
    }
      public Command stopCmd() {
        return runOnce(() -> requestSpeeds(new ChassisSpeeds()));
    }

    public Translation2d getVelocity() {
        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(getSpeeds(), getHeading());
        return new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);
    }

    public void addVisionMeasurements(ArrayList<Vision.VisionMeasurement> measurements) {
        for (Vision.VisionMeasurement m : measurements) {
            // The Limelight timestamp is FPGA time; CTRE odometry runs on the Phoenix
            // timebase, so convert or the measurement lands in the wrong place in the
            // sample buffer. This also latency-compensates (timestamp = capture, not now).
            double timestamp = Utils.fpgaToCurrentTime(m.timestampSeconds());
            if (m.stdDevs() != null) {
                addVisionMeasurement(m.pose(), timestamp, m.stdDevs());
            } else {
                // Dynamic std devs disabled: CTRE applies its default vision std devs.
                addVisionMeasurement(m.pose(), timestamp);
            }
        }
    }

    public void requestSpeeds(ChassisSpeeds speeds) {
        fcRequest
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond);

        rcRequest
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond);
    }

    public void requestHeadingPID(Rotation2d targetHeading) {
        double omega = headingPID.calculate(getHeading().getRadians(), targetHeading.getRadians());
        omega = MathUtil.clamp(omega, -Constants.Drivetrain.maxAngularSpeed, Constants.Drivetrain.maxAngularSpeed);

        fcRequest.withRotationalRate(omega);
        rcRequest.withRotationalRate(omega);
    }

    public Command requestSpeedsCmd(DoubleSupplier vxSupplier, DoubleSupplier vySupplier, DoubleSupplier omegaSupplier) {
        return run(() -> requestSpeeds(
            new ChassisSpeeds(
                vxSupplier.getAsDouble(),
                vySupplier.getAsDouble(),
                omegaSupplier.getAsDouble()
            )
        ));
    }

    public Command setSubstateCmd(Substate substate) {
        return Commands.runOnce(() -> this.substate = substate);
    }

    @Override
    public void periodic() {
        // Apply the alliance-based field-centric perspective. Re-checked while disabled
        // so it picks up the alliance once the DS/FMS reports it, then locked in.
        if (!hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(alliance -> {
                setOperatorPerspectiveForward(alliance == Alliance.Red ? kRedPerspective : kBluePerspective);
                hasAppliedOperatorPerspective = true;
            });
        }

        Rotation2d targetHeading;

        switch (substate) {
            case SNAKE:
                if (getVelocity().getNorm() > Constants.Drivetrain.minSnakeVel) requestHeadingPID(getVelocity().getAngle());
                break;

            case AIM:
                targetHeading = ShotCalculator.getTargetParams().heading();
                requestHeadingPID(targetHeading.plus(Constants.Shooter.rotationOffset));
                break;

            case TRENCH_AND_BUMP:
                Pose2d pose = getEstimatedPose();
                targetHeading = (pose.getY() < Constants.Field.bumpLeftY && pose.getY() > Constants.Field.bumpRightY) ? new Rotation2d(45) : Rotation2d.kZero;
                requestHeadingPID(targetHeading);
                break;
            case TRUEIDLE:
                requestSpeeds(new ChassisSpeeds(0, 0, 0));
                break;
            default:
                break;
        }

        if (DriverStation.isAutonomous()) setControl(rcRequest);
        else setControl(fcRequest);

        field.setRobotPose(getEstimatedPose());
    }
}