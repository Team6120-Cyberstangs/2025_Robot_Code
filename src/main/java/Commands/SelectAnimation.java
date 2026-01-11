package Commands;

import frc.robot.Constants;
import frc.robot.subsystems.LightingSubsystem;


import edu.wpi.first.wpilibj2.command.Command;

public class SelectAnimation extends Command {
    private final LightingSubsystem m_Lighting;
    private final int m_animationNumber;
    

    public SelectAnimation(LightingSubsystem lighting, int animationNumber){
        m_Lighting = lighting;
        m_animationNumber = animationNumber;
        addRequirements(m_Lighting);
    }

    @Override
    public void initialize(){
        if(m_animationNumber == 1){
            m_Lighting.setAnimation(Constants.flashBlue);
        }
        else if(m_animationNumber == 2){
            m_Lighting.setAnimation(Constants.flashGray);
        }
        else if(m_animationNumber == 3){
            m_Lighting.setAnimation(Constants.solidGreen);
        }
    }


}