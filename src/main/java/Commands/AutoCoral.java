package Commands;
import frc.robot.Constants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.subsystems.LightingSubsystem;
import frc.robot.subsystems.VisionSubsystem;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import java.lang.annotation.Target;
import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class AutoCoral extends Command {
    private final VisionSubsystem m_vision;
    private final CommandSwerveDrivetrain m_drivetrain;
    private int heading;
    private String alignment;
    private int targetID;
    private Pose2d targetPose;
    private double targetHeading;
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    int curID;

    


    public final ProfiledPIDController m_controllerX =
      new ProfiledPIDController(
          Constants.kAutoDriveP,
          Constants.kAutoDriveI,
          Constants.kAutoDriveD,
          new TrapezoidProfile.Constraints(
              0,
              0));


    public final ProfiledPIDController m_controllerY =
    new ProfiledPIDController(
        Constants.kAutoDriveP,
        Constants.kAutoDriveI,
        Constants.kAutoDriveD,
        new TrapezoidProfile.Constraints(
            0,
            0));

    public final ProfiledPIDController m_turnController =
    new ProfiledPIDController(
        .08, //Constants.kAutoTurnP
        Constants.kAutoTurnI,
        Constants.kAutoTurnD,
        new TrapezoidProfile.Constraints(
            0,
            0));
    

    private static List<Pose2d> tags = new ArrayList<>();



    public AutoCoral(VisionSubsystem vision, CommandSwerveDrivetrain drivetrain, String alignment){
        this.m_vision = vision;
        this.m_drivetrain = drivetrain;
        this.alignment = alignment;
        this.targetID = targetID;
        for(int i : List.of(7,9,10,11,6,8,22,21,20,19,17,18))
        {
            tags.add(AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded).getTagPose(i).get().toPose2d());
        }
        addRequirements(m_vision, m_drivetrain);

        
    }

    //Pose2d tag = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded).getTagPose(7).get().toPose2d();
//Create a transform of 0.5m left, 0.5m back, and no rotation (front away from tag)

//This pose is now the desired position and orientation to drive to


    @Override
    public void initialize(){
        m_turnController.enableContinuousInput(-180, 180); //This isn't supposed to go here but I don't know where to put it -Dylan
        // if(targetID == 0){
        //     curID = 
        // }
        // else{
        //     curID = targetID;
        //     if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue){
        //         if(curID == 9){
        //             curID = 22;
        //         }
        //         else if(curID == 10){
        //             curID = 21;
        //         }
        //         else if(curID == 11){
        //             curID = 20;
        //         }
        //         else if(curID == 6){
        //             curID = 19;
        //         }
        //         else if(curID == 8){
        //             curID = 17;
        //         }
        //     }
            
            
        // }
        
        // if(curID != -1){
        //     Pose2d tag = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded).getTagPose(curID).get().toPose2d();
        {
            Pose2d tag = m_drivetrain.getState().Pose.nearest(tags);
            SmartDashboard.putString("tag", tag.toString());
            Transform2d rightside = new Transform2d(new Pose2d(), new Pose2d(Constants.autoAimRightXOffset,Constants.autoAimRightYOffset,new Rotation2d(Math.PI)));
            Transform2d leftside = new Transform2d(new Pose2d(), new Pose2d(Constants.autoAimLeftXOffset,Constants.autoAimLeftYOffset,new Rotation2d(Math.PI)));
            if(alignment == "Right"){
                targetPose = tag.transformBy(rightside);
            }
            else if (alignment == "Left"){
                targetPose = tag.transformBy(leftside);
            }
                
            m_controllerX.setGoal(targetPose.getX());
            m_controllerY.setGoal(targetPose.getY());
            m_turnController.setGoal(targetPose.getRotation().getDegrees());
        }
        


        
    }

    @Override
    public void execute(){
        SwerveRequest request = new SwerveRequest.Idle();
        
        if (curID != -1){ //was  if (curID != -1){ 
            SmartDashboard.putString("robotPose", m_drivetrain.getState().Pose.toString());
            SmartDashboard.putString("TargetPose", targetPose.toString());
            SmartDashboard.putNumber("robotX", m_drivetrain.getState().Pose.getX());
            SmartDashboard.putNumber("target X", targetPose.getX());

            if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red){            
                request = drive.withVelocityX(-m_controllerX.calculate(m_drivetrain.getState().Pose.getX())) // Drive forward with negative Y (forward)
                    .withVelocityY(-m_controllerY.calculate(m_drivetrain.getState().Pose.getY())) //May have to be negative value?
                    .withRotationalRate(m_turnController.calculate(m_drivetrain.getState().Pose.getRotation().getDegrees()) // Drive counterclockwise with negative X (left)
                    );
            }
            else{
                request = drive.withVelocityX(m_controllerX.calculate(m_drivetrain.getState().Pose.getX())) // Drive forward with negative Y (forward)
                    .withVelocityY(m_controllerY.calculate(m_drivetrain.getState().Pose.getY())) //May have to be negative value?
                    .withRotationalRate(m_turnController.calculate(m_drivetrain.getState().Pose.getRotation().getDegrees())// Drive counterclockwise with negative X (left)
                    ); 
            }
            
            m_drivetrain.setControl(request);
            SmartDashboard.putNumber("TargetHeading", targetPose.getRotation().getDegrees());
            SmartDashboard.putNumber("HeadingPID", m_turnController.calculate(m_drivetrain.getState().RawHeading.getDegrees()));
            SmartDashboard.putNumber("XCalc", m_controllerX.calculate(m_drivetrain.getState().Pose.getX()));
        }

        //m_drivetrain.applyRequest(() ->
        //drive.withVelocityY(.6) // Drive forward with negative Y (forward)
        //);
        //m_drivetrain.setControl(drive.withVelocityY(.6));

    }

    @Override
    public boolean isFinished(){
        SmartDashboard.putNumber("CurrentID", curID);
        return curID == -1;
    }



    @Override
    public void end(boolean interrupted){
        m_drivetrain.setControl(new SwerveRequest.Idle());
    }
}
