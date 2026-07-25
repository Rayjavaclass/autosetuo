// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Set;

import org.littletonrobotics.junction.Logger;

import com.fasterxml.jackson.databind.util.Named;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.events.EventTrigger;
import com.pathplanner.lib.events.PointTowardsZoneTrigger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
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

    private Drivetrain drivetrain;
    private Vision vision;

    private Shooter shooter;
    private Transfer transfer;
    private Spindexer spindexer;
    private Intake intake;

    private SendableChooser<Command> autoChooser;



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
        
        NamedCommands.registerCommand("Intake", fsm.requestStateCmd(State.INTAKE));
        NamedCommands.registerCommand("Idle", fsm.requestStateCmd(State.IDLE));
        NamedCommands.registerCommand("Shoot-5", Commands.sequence(
            fsm.requestStateCmd(State.SHOOT),
            Commands.waitSeconds(5),
            fsm.requestStateCmd(State.IDLE),
            Commands.waitUntil(() -> fsm.getState() == State.IDLE)
        ));
        NamedCommands.registerCommand("Shoot-10", Commands.sequence(
            fsm.requestStateCmd(State.SHOOT),
            Commands.waitSeconds(5),
            fsm.requestStateCmd(State.IDLE),
            Commands.waitUntil(() -> fsm.getState() == State.IDLE)
        ));
        
        configureFSM();
        configureBindings();

        // Build the chooser after NamedCommands are registered and AutoBuilder is
        // configured (done in the Drivetrain constructor). buildAutoChooser() loads
        // and constructs every auto in deploy/pathplanner/autos now, at startup, so
        // the selected auto is ready instantly when auto begins.
        autoChooser = AutoBuilder.buildAutoChooser("1 Pass Auto");
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }
    /**
     * Reschedules the state-machine master loop. Call this after
     * CommandScheduler.cancelAll(), which otherwise kills the loop that was
     * originally scheduled in the constructor and leaves requestStateCmd inert.
     */
    public void reinitStateMachine() {
        fsm.initialize(State.STOW);
    }

    public Command getAutonomousCommand() {
        // Preloaded at startup by buildAutoChooser(); just return the driver's pick.
        return autoChooser.getSelected();
    }


    private void configureFSM() { 
        fsm.configureState(
            State.STOW,
            () -> intake.setSubstateCmd(Intake.Substate.STOW),
            Commands::none,
            () -> intake.setSubstateCmd(Intake.Substate.OFF)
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
               // drivetrain.setSubstateCmd(Drivetrain.Substate.AIM),
                intake.setSubstateCmd(Intake.Substate.OSCILLATE),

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
        fsm.addTransition(State.SHOOT_AND_INTAKE, State.SHOOT, () -> intake.setSubstateCmd(Intake.Substate.OSCILLATE));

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

        controller.b()
            .onTrue(fsm.requestStateCmd(State.UNJAM))
            .onFalse(fsm.requestStateCmd(State.IDLE));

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

    /**
     * Returns whether the hub is currently active for our alliance. Mirrors the WPILib game data
     * spec: game data char = alliance whose hub goes inactive first (active in Shifts 2 & 4).
     */
    public static boolean isHubActive(double matchTime) {
        var alliance = DriverStation.getAlliance();
        if (alliance.isEmpty()) return false;
        if (DriverStation.isAutonomousEnabled()) return true;
        if (!DriverStation.isTeleopEnabled()) return false;

        String gameData = DriverStation.getGameSpecificMessage();
        if (gameData.isEmpty()) return true; // data not yet received; assume active

        boolean redInactiveFirst =
            switch (gameData.charAt(0)) {
            case 'R' -> true;
            case 'B' -> false;
            default -> {
                yield true;
            } // invalid data; assume active
            };

        // Named alliance (goes inactive first) is active in Shifts 2 & 4.
        // shift1ActiveForUs = true  → our hub is on in Shifts 1 & 3
        // shift1ActiveForUs = false → our hub is on in Shifts 2 & 4
        boolean shift1ActiveForUs =
            alliance.get() == Alliance.Red ? !redInactiveFirst : redInactiveFirst;

        if (matchTime > 130) return true;
        if (matchTime > 105) return shift1ActiveForUs;
        if (matchTime > 80) return !shift1ActiveForUs;
        if (matchTime > 55) return shift1ActiveForUs;
        if (matchTime > 30) return !shift1ActiveForUs;
        return true; // end game
    }

    public void periodic() {
        drivetrain.addVisionMeasurements(vision.getPoseEstimates());

        Logger.recordOutput("Robot Pose", drivetrain.getEstimatedPose());
        Logger.recordOutput("Target Pose", ShotCalculator.getTargetPose());

        Logger.recordOutput("Robot State", fsm.getState().toString());
        Logger.recordOutput("Robot Requested State", fsm.getRequestState());
    }
}