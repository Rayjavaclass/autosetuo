package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSim extends SubsystemBase {
    
    private double m_currentHopperExtension = 0.25; 
    private double m_currentIntakeAngleRad = Math.PI / 4.0; 

    private double m_targetHopperExtension = 0.25;
    private double m_targetIntakeAngleRad = Math.PI / 4.0; 

    public boolean isExtended = false;
    public static int fuelStored = 0;

    @Override
    public void periodic() {
        m_currentHopperExtension = MathUtil.interpolate(m_currentHopperExtension, m_targetHopperExtension, 0.15);
        m_currentIntakeAngleRad = MathUtil.interpolate(m_currentIntakeAngleRad, m_targetIntakeAngleRad, 0.15);
    }

    public Command deploy() {
        return Commands.parallel(
            Commands.runOnce(() -> m_targetHopperExtension = 0.0),      
            Commands.runOnce(() -> m_targetIntakeAngleRad = Math.PI),  
            Commands.runOnce(() -> isExtended = true, this)
        );
    }

    
    public Command retract() {
        return Commands.parallel(
            Commands.runOnce(() -> m_targetIntakeAngleRad = Math.PI / 4.0), 
            Commands.runOnce(() -> m_targetHopperExtension = 0.25),         
            Commands.runOnce(() -> isExtended = false, this)
        );
    }

    public boolean canIntake() {
        return isExtended && fuelStored < 54;
    }
 
    public double getHopperExtension() { return m_currentHopperExtension; }
    public double getIntakeAngleRad() { return m_currentIntakeAngleRad; }
}