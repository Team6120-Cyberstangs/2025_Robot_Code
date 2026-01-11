package Commands;
import frc.robot.subsystems.ClimberSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ClimberDown extends Command {
    private final ClimberSubsystem m_climber;



    public ClimberDown(ClimberSubsystem climber){
        m_climber = climber;
        addRequirements(m_climber);
    }

    @Override
    public void initialize(){
        m_climber.manualMove(.8);
    }

    @Override
    public void end(boolean interrupted){
        m_climber.stop();
    }
}
