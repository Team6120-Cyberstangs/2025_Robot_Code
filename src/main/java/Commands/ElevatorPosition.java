package Commands;
import frc.robot.subsystems.ElevatorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ElevatorPosition extends Command {
    private final ElevatorSubsystem m_elevator;
    private final double m_setpoint;



    public ElevatorPosition(double setpoint, ElevatorSubsystem elevator){
        m_setpoint = setpoint;
        m_elevator = elevator;
        addRequirements(m_elevator);
    }

    @Override
    public void initialize(){
        m_elevator.moveElevator(m_setpoint);
    }

    @Override
    public void end(boolean interrupted){
    }
}
