package Commands;
import frc.robot.subsystems.FloorAlgaeSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class IntakeAlgae extends Command {
    private final FloorAlgaeSubsystem m_floorAlgae;




    public IntakeAlgae(FloorAlgaeSubsystem floorAlgae){
        m_floorAlgae = floorAlgae;
        addRequirements(m_floorAlgae);
    }

    @Override
    public void initialize(){
        m_floorAlgae.setSpeed(-.8);
  
    }

    @Override
    public void end(boolean interrupted){
        m_floorAlgae.stop();
    }
}
