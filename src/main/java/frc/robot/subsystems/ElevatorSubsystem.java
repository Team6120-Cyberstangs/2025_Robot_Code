package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.signals.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ElevatorSubsystem extends SubsystemBase {
    private final TalonFX upAndDown1 = new TalonFX(Constants.kElevator1ID, "Drivetrain");
    private final TalonFX upAndDown2 = new TalonFX(Constants.kElevator2ID, "Drivetrain");
    private final CANcoder upAndDownCount = new CANcoder(Constants.kElevatorEncoderID, "Drivetrain");
    private final StatusSignal<Angle> position;
    final MotionMagicVoltage m_request = new MotionMagicVoltage(0);

    public ElevatorSubsystem() {

        var upAndDownConfiguration = new TalonFXConfiguration().withCurrentLimits(
                new CurrentLimitsConfigs()
                        // Swerve azimuth does not require much torque output, so we can set a
                        // relatively low
                        // stator current limit to help avoid brownouts without impacting performance.
                        .withStatorCurrentLimit(Amps.of(60))
                        .withStatorCurrentLimitEnable(true));

        upAndDownConfiguration.withSoftwareLimitSwitch(
                new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(true)
                        .withForwardSoftLimitThreshold(4.75)
                        .withReverseSoftLimitEnable(false)
                        .withReverseSoftLimitThreshold(.02));

        var upAndDownMotionMagicConfig = upAndDownConfiguration.MotionMagic;

        upAndDownConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        upAndDownConfiguration.Feedback.FeedbackRemoteSensorID = Constants.kElevatorEncoderID;
        upAndDownConfiguration.Feedback.RotorToSensorRatio = 5.33;

        upAndDownConfiguration.Slot0.kP = Constants.kElevatorP; // An error of 1 rotation results in 2.4 V output
        upAndDownConfiguration.Slot0.kI = Constants.kElevatorI; // No output for integrated error
        upAndDownConfiguration.Slot0.kD = Constants.kElevatorD; // A velocity of 1 rps results in 0.1 V output
        upAndDownConfiguration.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        upAndDownConfiguration.Slot0.kG = Constants.kElevatorG;
        upAndDownConfiguration.Slot0.kV = Constants.kElevatorV;
        upAndDownConfiguration.Slot0.kA = Constants.kElevatorA;

        upAndDownMotionMagicConfig.MotionMagicCruiseVelocity = 20;
        upAndDownMotionMagicConfig.MotionMagicAcceleration = 40;
        upAndDownMotionMagicConfig.MotionMagicJerk = 400;

        // PositionTorqueCurrentFOC positionTorqueControl = new
        // PositionTorqueCurrentFOC(Constants.elevatorLevel1).withSlot(0);

        upAndDown1.getConfigurator().apply(upAndDownConfiguration);
        upAndDown2.getConfigurator().apply(upAndDownConfiguration);
        upAndDown2.setControl(new Follower(Constants.kElevator1ID, false));
        upAndDown1.setNeutralMode(NeutralModeValue.Brake);
        upAndDown2.setNeutralMode(NeutralModeValue.Brake);

        // Create a motion profile with the given maximum velocity and maximum
        // acceleration constraints for the next setpoint.
        /*
         * final TrapezoidProfile m_profile =
         * new TrapezoidProfile(new TrapezoidProfile.Constraints(1.75, 0.75));
         * TrapezoidProfile.State m_goal = new TrapezoidProfile.State();
         * TrapezoidProfile.State m_setpoint = new TrapezoidProfile.State();
         */
        Constants.elevatorPosition = Constants.elevatorLevel1;

        /*
         * Dylan Profile
         * final TrapezoidProfile m_profile =
         * new TrapezoidProfile(new TrapezoidProfile.Constraints(1.75, 0.75)); //Most
         * Recent:1.75, 0.75
         * 
         * TrapezoidProfile.State m_goal = new TrapezoidProfile.State(setpoint,0);
         * TrapezoidProfile.State m_setpoint = new TrapezoidProfile.State();
         * final PositionVoltage m_request = new PositionVoltage(0).withSlot(0);
         * 
         * // calculate the next profile setpoint
         * m_setpoint = m_profile.calculate(0.020, m_setpoint, m_goal);
         */

        // upAndDown1.setControl(positionTorqueControl.withPosition(0)); //this is how
        // to move
        position = upAndDownCount.getPosition();

    }

    public double getElevatorPosition() {
        return upAndDownCount.getPosition().getValueAsDouble();
    }

    public void zeroElevatorPosition() {
        upAndDownCount.setPosition(0);
    }

    public void moveElevator(double setpoint) {
        // upAndDown1.setControl(new
        // PositionTorqueCurrentFOC((setpoint)).withFeedForward(0).withSlot(0));
        upAndDown1.setControl(m_request.withPosition(setpoint));
    }

    // public void manualMove(double speed){
    // upAndDown1.setControl(new DutyCycleOut(speed).withEnableFOC(true));
    // }

    public void stop() {
        upAndDown1.setControl(new DutyCycleOut(0).withEnableFOC(true));
    }

    public TalonFX getMotor1() {
        return this.upAndDown1;
    }

    public TalonFX getMotor2() {
        return this.upAndDown2;
    }

    public void log() {
        SmartDashboard.putNumber("Elevator Position", getElevatorPosition());
    }

    @Override
    public void periodic() {
        super.periodic();
        log();
    }

}