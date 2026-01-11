package Commands;

import frc.robot.subsystems.CoralSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class IntakeCoral extends Command {
    private final CoralSubsystem m_coralShooter;



    public IntakeCoral(CoralSubsystem coralShooter){
        m_coralShooter = coralShooter;
        addRequirements(m_coralShooter);
    }

    @Override
    public void initialize(){

        m_coralShooter.setSpeed(.2); //was .2 end states

        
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
        return m_coralShooter.getIntakeProx();
    }
    
    @Override
    public void end(boolean interrupted){
        m_coralShooter.stop();

    }
}
