package Commands;
import frc.robot.subsystems.CoralSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ShootCoral extends Command {
    private final CoralSubsystem m_coralShooter;



    public ShootCoral(CoralSubsystem coralShooter){
        m_coralShooter = coralShooter;
        addRequirements(m_coralShooter);
    }

    @Override
    public void initialize(){
        m_coralShooter.setSpeed(.4); //was .8 end states

        
    }



    @Override
    public void end(boolean interrupted){
        m_coralShooter.stop();
    }
}
