
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.signals.*;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ClimberSubsystem extends SubsystemBase {
    private final CANBus canivore = new CANBus("Drivetrain");
    private final TalonFX climberMotor = new TalonFX(Constants.kClimberID, canivore);
    private final DutyCycleOut dutySpeed = new DutyCycleOut(0);
    private final StatusSignal<Angle> climberPosition;

    public ClimberSubsystem() {

        var climberConfiguration = new TalonFXConfiguration().withCurrentLimits(
                new CurrentLimitsConfigs()
                        // Swerve azimuth does not require much torque output, so we can set a
                        // relatively low
                        // stator current limit to help avoid brownouts without impacting performance.
                        .withStatorCurrentLimit(Amps.of(90))
                        .withStatorCurrentLimitEnable(true));

        climberConfiguration.withSoftwareLimitSwitch(
                new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold((Constants.climberForwardLimit * Constants.climberRatio) / 360)
                        .withReverseSoftLimitEnable(true)
                        .withReverseSoftLimitThreshold((Constants.climberReverseLimit * Constants.climberRatio) / 360));

        climberConfiguration.Slot0.kP = Constants.kElevatorP; // An error of 1 rotation results in 2.4 V output
        climberConfiguration.Slot0.kI = Constants.kElevatorI; // No output for integrated error
        climberConfiguration.Slot0.kD = Constants.kElevatorD; // A velocity of 1 rps results in 0.1 V output

        final PositionTorqueCurrentFOC positionTorqueControl = new PositionTorqueCurrentFOC(0).withSlot(0);

        climberMotor.setNeutralMode(NeutralModeValue.Brake);

        climberMotor.setPosition(0);

        climberMotor.getConfigurator().apply(climberConfiguration);

        climberPosition = climberMotor.getPosition();

        // climberMotor.setControl(positionTorqueControl.withPosition(0)); //this is how
        // to move

    }

    public void manualMove(double speed) {
        climberMotor.setControl(dutySpeed.withOutput(speed).withEnableFOC(true));
    }

    public void stop() {
        climberMotor.setControl(dutySpeed.withOutput(0).withOverrideBrakeDurNeutral(true));
    }

    public TalonFX getClimberMotor() {
        return this.climberMotor;
    }

    public double getClimberPosition() {
        return climberPosition.getValueAsDouble() / Constants.climberRatio * 360;
    }

    public void log() {
        SmartDashboard.putNumber("Climber Position", getClimberPosition());
    }

    @Override
    public void periodic() {
        super.periodic();
        log();
    }

}