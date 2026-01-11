package Commands;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ShootCoralL4 extends Command {
    private final CoralSubsystem m_coralShooter;
    private final ElevatorSubsystem m_elevatorSubsystem;



    public ShootCoralL4(CoralSubsystem coralShooter, ElevatorSubsystem elevatorSubsystem){
        m_coralShooter = coralShooter;
        m_elevatorSubsystem = elevatorSubsystem;

        addRequirements(m_coralShooter, m_elevatorSubsystem);
    }

    @Override
    public void initialize(){
        m_coralShooter.setSpeed(.6);
    }

    @Override
    public void execute(){
        //m_elevatorSubsystem.moveElevator(m_elevatorSubsystem.getElevatorPosition() +.5);
    }


    @Override
    public void end(boolean interrupted){
        m_coralShooter.stop();
    }
}
