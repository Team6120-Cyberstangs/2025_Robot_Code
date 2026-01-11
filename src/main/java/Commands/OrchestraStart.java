package Commands;
// import frc.robot.Robot;
// import frc.robot.subsystems.ElevatorSubsystem;
// import frc.robot.subsystems.ClimberSubsystem;
// import frc.robot.subsystems.CommandSwerveDrivetrain;

// import com.ctre.phoenix6.Orchestra;

// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.Command;


/*public class OrchestraStart extends Command {
    private final ElevatorSubsystem m_elevator;
    private final ClimberSubsystem m_climber;
    private final CommandSwerveDrivetrain m_drivetrain;
    public final Orchestra m_orchestra = new Orchestra();



    public OrchestraStart(ElevatorSubsystem elevator, ClimberSubsystem climber, CommandSwerveDrivetrain drivetrain){
        m_elevator = elevator;
        m_climber = climber;
        m_drivetrain = drivetrain;

        drivetrain.getModule(0).getDriveMotor();

        m_orchestra.addInstrument(elevator.getMotor1());
        m_orchestra.addInstrument(elevator.getMotor2());
        m_orchestra.addInstrument(climber.getClimberMotor());
        m_orchestra.addInstrument(drivetrain.getModule(0).getDriveMotor());
        m_orchestra.addInstrument(drivetrain.getModule(0).getSteerMotor());

        m_orchestra.addInstrument(drivetrain.getModule(1).getDriveMotor());
        m_orchestra.addInstrument(drivetrain.getModule(1).getSteerMotor());

        m_orchestra.addInstrument(drivetrain.getModule(2).getDriveMotor());
        m_orchestra.addInstrument(drivetrain.getModule(2).getSteerMotor());

        m_orchestra.addInstrument(drivetrain.getModule(3).getDriveMotor());
        m_orchestra.addInstrument(drivetrain.getModule(3).getSteerMotor());

        addRequirements(m_elevator, m_climber, m_drivetrain);
    }

    @Override
    public void initialize(){

        SmartDashboard.putString("Music Load", m_orchestra.loadMusic("6120.chrp").toString());
        m_orchestra.play();
    }

    @Override
    public void end(boolean interrupted){

    }
}*/
