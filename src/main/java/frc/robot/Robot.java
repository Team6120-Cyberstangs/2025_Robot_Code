// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.VisionSubsystem;

public class Robot extends TimedRobot {
  private Command m_autonomousCommand;
  private Field2d m_field = new Field2d();
  private final RobotContainer m_robotContainer;
  Timer m_gcTimer = new Timer();
  

  public Robot() {
    m_robotContainer = new RobotContainer();
    m_gcTimer.start();

    
    // Do this in either robot or subsystem init
    SmartDashboard.putData("Field", m_field);
  }

  @Override
  public void robotPeriodic() {

    SmartDashboard.putNumber("Robot Heading", m_robotContainer.drivetrain.getState().Pose.getRotation().getDegrees());

    m_robotContainer.VisionSubsystem.getUnreadResults();

    if (m_gcTimer.advanceIfElapsed(5)) {
      System.gc();
    }

    CommandScheduler.getInstance().run(); 

    SmartDashboard.putNumber("Elevator Position commanded", Constants.elevatorPosition);

    // var driveState = m_robotContainer.drivetrain.getState();
    // double headingDeg = driveState.Pose.getRotation().getDegrees();
    // double omegaRps = Units.radiansToRotations(driveState.Speeds.omegaRadiansPerSecond);

    //LimelightHelpers.SetRobotOrientation("limelight", headingDeg, 0, 0, 0, 0, 0);
    var visionEst = m_robotContainer.VisionSubsystem.getEstimatedGlobalPose();


      //With Standard devation
          visionEst.ifPresent(
      est -> {
          // Change our trust in the measurement based on the tags we can see

          double sum = 0;
					for (PhotonTrackedTarget target : est.targetsUsed) {
						Translation2d tagPosition = m_robotContainer.VisionSubsystem.aprilTagFieldLayout.getTagPose(target.getFiducialId()).get()
								.getTranslation().toTranslation2d();
						sum += est.estimatedPose.toPose2d().getTranslation().getDistance(tagPosition);
					}
					sum /= est.targetsUsed.size();
					double distanceRatio = sum;

          var stddevs = m_robotContainer.VisionSubsystem.getVisionWeights(distanceRatio,est.targetsUsed.size() );


          m_robotContainer.drivetrain.addVisionMeasurement(
                  est.estimatedPose.toPose2d(), est.timestampSeconds, stddevs);
      });

      // Not needed.
      // visionEst.ifPresent(
      //   est -> {

      //       m_robotContainer.drivetrain.addVisionMeasurement(
      //               est.estimatedPose.toPose2d(), est.timestampSeconds);
      //   });


        m_field.setRobotPose(m_robotContainer.drivetrain.getState().Pose);
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      m_autonomousCommand.schedule();
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  @Override
  public void simulationPeriodic() {}
}
