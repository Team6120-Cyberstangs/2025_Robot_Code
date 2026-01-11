
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;


import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.DigitalInput;

public class CoralSubsystem extends SubsystemBase{
    private final SparkMax coralShooter= new SparkMax(Constants.coralShooterID, MotorType.kBrushless);

    private final DigitalInput chuteProx = new DigitalInput(3);
    private final DigitalInput intakeProx = new DigitalInput(4);

    public CoralSubsystem(){
        

    }


    public Boolean getIntakeProx(){
        return intakeProx.get() == false;
    }

    public Boolean getChuteProx(){
        return chuteProx.get() == false;
    }

    public void setSpeed(double speed){
        coralShooter.set(-speed);
    }

    public void stop(){
        coralShooter.set(0);
    }

    
}