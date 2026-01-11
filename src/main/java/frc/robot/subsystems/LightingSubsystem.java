package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.StrobeAnimation;

public class LightingSubsystem extends SubsystemBase{

    private final CANdle Candle = new CANdle(Constants.candleID, "rio");
    
    public LightingSubsystem(){
        
    }

    public void setAnimation(StrobeAnimation animation){
        Candle.animate(animation);
    }


}
