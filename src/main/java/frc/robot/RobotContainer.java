// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Set;

import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj2.command.Command;
import com.pathplanner.lib.events.EventTrigger;
import com.pathplanner.lib.events.PointTowardsZoneTrigger;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.List;
import frc.robot.auto.AutoRoutines;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.Optional;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.StateMachine.State;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Spindexer;
import frc.robot.subsystems.Transfer;
import frc.robot.subsystems.Vision;
import frc.robot.subsystems.Drivetrain.Substate;

public class RobotContainer {
    private StateMachine fsm;
    private CommandXboxController controller;
    private final SendableChooser<Command> autoChooser;
    private AutoRoutines autoRoutines;
    private Drivetrain drivetrain;
    private Vision vision;

    private Shooter shooter;
    private Transfer transfer;
    private Spindexer spindexer;
    private Intake intake;



    public RobotContainer() {
        fsm = new StateMachine();
        controller = new CommandXboxController(Constants.controllerID);

        drivetrain = new Drivetrain(
            Constants.Drivetrain.drivetrainConfig,
            Constants.odomFrequency,
            Constants.Drivetrain.frontLeftConfig, Constants.Drivetrain.frontRightConfig, Constants.Drivetrain.backLeftConfig, Constants.Drivetrain.backRightConfig
        );
        vision = new Vision();
        intake = new Intake(Constants.Intake.pivotMotorID, Constants.Intake.topRollerMotorID, Constants.Intake.bottomRollerMotorID);
        shooter = new Shooter(Constants.Shooter.leftFlywheelMotorID, Constants.Shooter.rightFlywheelMotorID, Constants.Shooter.hoodMotorID);
        transfer = new Transfer(Constants.Transfer.motorID);
        spindexer = new Spindexer(Constants.Spindexer.motorID);

        ShotCalculator.configure(
            drivetrain::getEstimatedPose,
            drivetrain::getVelocity
        );
        
        NamedCommands.registerCommand("intaking", fsm.requestStateCmd(State.INTAKE));
        NamedCommands.registerCommand("shooting", fsm.requestStateCmd(State.SHOOT));        
        NamedCommands.registerCommand("Driving", fsm.requestStateCmd(State.INTAKE_AND_SNAKE));
        NamedCommands.registerCommand("IDLE", fsm.requestStateCmd(State.IDLE));
        NamedCommands.registerCommand("Brake", Commands.runOnce(drivetrain::seedFieldCentric)); // or a dedicated brake command if you have one
        NamedCommands.registerCommand("SetStateIntake", fsm.requestStateCmd(State.INTAKE));
        NamedCommands.registerCommand("SetStateShoot", fsm.requestStateCmd(State.SHOOT));
        NamedCommands.registerCommand("RequestIntake", fsm.requestStateCmd(State.INTAKE));
        NamedCommands.registerCommand("RequestShoot", fsm.requestStateCmd(State.SHOOT));
        NamedCommands.registerCommand("RequestIdle", fsm.requestStateCmd(State.IDLE));
        NamedCommands.registerCommand("Snake", fsm.requestStateCmd(State.INTAKE_AND_SNAKE));
        new EventTrigger("intaking")
            .onTrue(fsm.requestStateCmd(State.INTAKE))
            .onFalse(fsm.requestStateCmd(State.STOW));

        new EventTrigger("shooting")
            .onTrue(fsm.requestStateCmd(State.SHOOT_AND_INTAKE))
            .onFalse(fsm.requestStateCmd(State.IDLE));

        new EventTrigger("intaking2")
            .onTrue(fsm.requestStateCmd(State.INTAKE))
            .onFalse(fsm.requestStateCmd(State.STOW));

        new EventTrigger("WAIT")
            .onTrue(Commands.waitSeconds(5))
            .onFalse(Commands.none());
        new EventTrigger("IDLE")
            .onTrue(fsm.requestStateCmd(State.IDLE))
            .onFalse(fsm.requestStateCmd(State.STOW));

        configureFSM();
        configureBindings();
        autoRoutines = new AutoRoutines(fsm, drivetrain);
        autoChooser = autoRoutines.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);

        
        
        boolean isCompetition = true;

    // Build an auto chooser. This will use Commands.none() as the default option.
    // As an example, this will only show autos that start with "comp" while at
    // competition as defined by the programmer


    SmartDashboard.putData("Auto Chooser", autoChooser);

        
    }
    public Command getAutonomousCommand() {
    // This method loads the auto when it is called, however, it is recommended
    // to first load your paths/autos when code starts, then return the
    // pre-loaded auto/path
    return autoChooser.getSelected();

  }
    

    private void configureFSM() {
        fsm.configureState(
            State.IDLE,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.DRIVE),
                shooter.setSubstateCmd(Shooter.Substate.IDLE),
                transfer.setSubstateCmd(Transfer.Substate.OFF),
                spindexer.setSubstateCmd(Spindexer.Substate.OFF),
                intake.setSubstateCmd(Intake.Substate.OFF)
            ),
            Commands::none,
            Commands::none
        );
        
        fsm.configureState(
            State.STOW,
            () -> intake.setSubstateCmd(Intake.Substate.STOW),
            Commands::none,
            () -> intake.setSubstateCmd(Intake.Substate.OFF)
        );

        fsm.configureState(
            State.TRUEIDLE,
            () -> drivetrain.setSubstateCmd(Drivetrain.Substate.TRUEIDLE),
            Commands::none,
            () -> drivetrain.setSubstateCmd(Drivetrain.Substate.DRIVE)
        );

        fsm.configureState(
            State.INTAKE,
            () -> intake.setSubstateCmd(Intake.Substate.ON),
            Commands::none,
            () -> intake.setSubstateCmd(Intake.Substate.OFF)
        );

        fsm.configureState(
            State.INTAKE_AND_SNAKE,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.SNAKE),
                intake.setSubstateCmd(Intake.Substate.ON)
            ),
            Commands::none,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.DRIVE),
                intake.setSubstateCmd(Intake.Substate.OFF)
            )
        );
        
        fsm.configureState(
            State.SHOOT,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.AIM),
                intake.setSubstateCmd(Intake.Substate.RAMP),

                shooter.setSubstateCmd(Shooter.Substate.REV),
                transfer.setSubstateCmd(Transfer.Substate.UNJAM),
                spindexer.setSubstateCmd(Spindexer.Substate.UNJAM),
                Commands.waitSeconds(0.3),

                transfer.setSubstateCmd(Transfer.Substate.ON),
                spindexer.setSubstateCmd(Spindexer.Substate.ON)
            ),
            Commands::none,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.DRIVE),
                intake.setSubstateCmd(Intake.Substate.OFF),

                spindexer.setSubstateCmd(Spindexer.Substate.OFF),
                Commands.waitSeconds(0.3),

                shooter.setSubstateCmd(Shooter.Substate.IDLE),
                transfer.setSubstateCmd(Transfer.Substate.OFF)
            )
        );

        fsm.configureState(
            State.SHOOT_AND_INTAKE,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.AIM),
                intake.setSubstateCmd(Intake.Substate.ON),

                shooter.setSubstateCmd(Shooter.Substate.REV),
                transfer.setSubstateCmd(Transfer.Substate.UNJAM),
                spindexer.setSubstateCmd(Spindexer.Substate.UNJAM),
                Commands.waitSeconds(0.3),

                transfer.setSubstateCmd(Transfer.Substate.ON),
                spindexer.setSubstateCmd(Spindexer.Substate.ON)
            ),
            Commands::none,
            () -> Commands.sequence(
                drivetrain.setSubstateCmd(Drivetrain.Substate.DRIVE),
                intake.setSubstateCmd(Intake.Substate.OFF),

                spindexer.setSubstateCmd(Spindexer.Substate.OFF),
                Commands.waitSeconds(0.3),

                shooter.setSubstateCmd(Shooter.Substate.IDLE),
                transfer.setSubstateCmd(Transfer.Substate.OFF)
            )
        );
        

        fsm.addTransition(State.SHOOT, State.SHOOT_AND_INTAKE, () -> intake.setSubstateCmd(Intake.Substate.ON));
        fsm.addTransition(State.SHOOT_AND_INTAKE, State.SHOOT, () -> intake.setSubstateCmd(Intake.Substate.RAMP));

        fsm.configureState(
            State.TRENCH,
            () -> drivetrain.setSubstateCmd(Substate.TRENCH_AND_BUMP),
            Commands::none,
            () -> drivetrain.setSubstateCmd(Substate.DRIVE)
        );

        fsm.configureState(
            State.UNJAM,
            () -> Commands.sequence(
                shooter.setSubstateCmd(Shooter.Substate.UNJAM),
                transfer.setSubstateCmd(Transfer.Substate.UNJAM),
                spindexer.setSubstateCmd(Spindexer.Substate.UNJAM),
                intake.setSubstateCmd(Intake.Substate.UNJAM)
            ),
            Commands::none,
            () -> Commands.sequence(
                shooter.setSubstateCmd(Shooter.Substate.IDLE),
                transfer.setSubstateCmd(Transfer.Substate.OFF),
                spindexer.setSubstateCmd(Spindexer.Substate.OFF),
                intake.setSubstateCmd(Intake.Substate.OFF)
            )
        );
        
        fsm.initialize(State.STOW);
    }

    private void configureBindings() {
        drivetrain.setDefaultCommand(
            drivetrain.requestSpeedsCmd(
                () -> -controller.getLeftY() * Constants.Drivetrain.maxSpeed,
                () -> -controller.getLeftX() * Constants.Drivetrain.maxSpeed,
                () -> -controller.getRightX() * Constants.Drivetrain.maxAngularSpeed
            )
        );

        controller.x().onTrue(Commands.runOnce(drivetrain::seedFieldCentric));

        controller.a()
            .onTrue(
                Commands.either(
                    fsm.requestStateCmd(State.STOW),
                    fsm.requestStateCmd(State.IDLE),
                    () -> fsm.getState() != State.STOW
                )
            );
        

        controller.y()
            .onTrue(fsm.requestStateCmd(State.TRENCH))
            .onFalse(fsm.requestStateCmd(State.IDLE));

        controller.leftBumper().or(controller.rightBumper())
            .whileTrue(
                Commands.defer(
                    () -> {
                        boolean lbPressed = controller.leftBumper().getAsBoolean(), rbPressed = controller.rightBumper().getAsBoolean();

                        if (lbPressed && !rbPressed) return fsm.requestStateCmd(State.INTAKE);
                        if (!lbPressed && rbPressed) return fsm.requestStateCmd(State.SHOOT);
                        return fsm.requestStateCmd(State.SHOOT_AND_INTAKE);
                    },
                    Set.of()
                ).repeatedly()
            )
            .onFalse(fsm.requestStateCmd(State.IDLE));

        controller.rightTrigger()
            .onTrue(fsm.requestStateCmd(State.INTAKE_AND_SNAKE))
            .onFalse(fsm.requestStateCmd(State.IDLE));
    }

    public void periodic() {
        drivetrain.addVisionMeasurements(vision.getPoseEstimates());

        Logger.recordOutput("Robot Pose", drivetrain.getEstimatedPose());
        Logger.recordOutput("Target Pose", ShotCalculator.getTargetPose());
        Logger.recordOutput("Robot State", fsm.getState().toString());
    }
}