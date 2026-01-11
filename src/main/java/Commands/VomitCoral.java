package Commands;
import frc.robot.subsystems.CoralSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class VomitCoral extends Command {
    private final CoralSubsystem m_coralShooter;



    public VomitCoral(CoralSubsystem coralShooter){
        m_coralShooter = coralShooter;
        addRequirements(m_coralShooter);
    }

    @Override
    public void initialize(){
        m_coralShooter.setSpeed(-.2);
    }

    @Override
    public void end(boolean interrupted){
        m_coralShooter.stop();
    }
}
