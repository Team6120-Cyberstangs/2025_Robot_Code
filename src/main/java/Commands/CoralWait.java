package Commands;
import frc.robot.subsystems.CoralSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class CoralWait extends Command {
    private final CoralSubsystem m_coralShooter;



    public CoralWait(CoralSubsystem coralShooter){
        this.m_coralShooter = coralShooter;
        addRequirements(m_coralShooter);
    }

    @Override
    public void initialize(){

        m_coralShooter.setSpeed(.3);
        
    }

    /*@Override
    public void execute(){
        if (m_coralShooter.getIntakeProx() == false){
            m_coralShooter.setSpeed(.1);
        }
        else{
            m_coralShooter.setSpeed(0);
        }
    }*/

    @Override
    public boolean isFinished(){
        return m_coralShooter.getChuteProx() || m_coralShooter.getIntakeProx();
    }
    
    @Override
    public void end(boolean interrupted){
        m_coralShooter.stop();
    }
}
