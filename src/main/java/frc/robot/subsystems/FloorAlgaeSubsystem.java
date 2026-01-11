
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

public class FloorAlgaeSubsystem extends SubsystemBase {
    private final SparkMax floorAlgaeMotor = new SparkMax(Constants.floorAlgaeID, MotorType.kBrushless);
    private final SparkMaxConfig currentLimitConfig = new SparkMaxConfig();

    public FloorAlgaeSubsystem() {
        currentLimitConfig.smartCurrentLimit(40);
        floorAlgaeMotor.configure(currentLimitConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void setSpeed(double speed) {
        floorAlgaeMotor.set(speed);
    }

    public void stop() {
        floorAlgaeMotor.set(0);
    }

}