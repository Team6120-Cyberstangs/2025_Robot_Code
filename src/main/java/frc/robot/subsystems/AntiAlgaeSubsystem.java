
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;


import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;


public class AntiAlgaeSubsystem extends SubsystemBase{
    private final SparkMax antiAlgaeMotor= new SparkMax(Constants.antiAlgaeID, MotorType.kBrushless);
    SparkMaxConfig currentLimitConfig = new SparkMaxConfig();

    public AntiAlgaeSubsystem(){
        currentLimitConfig.smartCurrentLimit(40);
        antiAlgaeMotor.configure(currentLimitConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters );
    }

    public void setSpeed(double speed){
        antiAlgaeMotor.set(speed);
    }

    public void stop(){
        antiAlgaeMotor.set(0);
    }

    
}