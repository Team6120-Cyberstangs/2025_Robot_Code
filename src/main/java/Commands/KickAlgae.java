package Commands;
import frc.robot.subsystems.AntiAlgaeSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class KickAlgae extends Command {
    private final AntiAlgaeSubsystem m_antiAlgae;



    public KickAlgae(AntiAlgaeSubsystem antiAlgae){
        m_antiAlgae = antiAlgae;
        addRequirements(m_antiAlgae);
    }

    @Override
    public void initialize(){
        m_antiAlgae.setSpeed(-.8);
    }

    @Override
    public void end(boolean interrupted){
        m_antiAlgae.stop();
    }
}
