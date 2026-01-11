// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
/* Controlles Layout
 *
 * Driver Controller
 * A: Brake
 * B: X-Mode
 * Y: stop intake
 * X: Vomit Coral
 * Right Trigger: Coral Shoot
 * Right Bumper: Algae Shoot
 * Right Stick:
 * Left Trigger: Algae Shoot Coral Intake
 * Left Bumper: Algae Intake
 * Left Stick:
 * Start: Vomit
 * Back: Reset Field Centric
 * 
 * Gunner Controller
 * A: L1 
 * B: L2
 * Y: L4
 * X: L3
 * Right Trigger:
 * Right Bumper:
 * Right Stick:
 * Left Trigger: Algae Intake
 * Left Bumper: Algae Spin
 * Left Stick:
 * Start: Algae Kicker
 * Back: Zero Elevator
 */









package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.pathplanner.lib.auto.NamedCommands;


import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import Commands.*;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.*;


public class RobotContainer {
    

    //private final SlewRateLimiter driveRamp = new SlewRateLimiter(10);
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.RobotCentric roboDrive = new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    
    private final SwerveRequest.FieldCentricFacingAngle driveHeading = new SwerveRequest.FieldCentricFacingAngle().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    // private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController driveController = new CommandXboxController(0);
    private final CommandXboxController gunnerController = new CommandXboxController(1);


    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();
    public final ClimberSubsystem climberSubsystem = new ClimberSubsystem();
    public final CoralSubsystem coralSubsystem = new CoralSubsystem();
    public final AntiAlgaeSubsystem antiAlgaeSubsystem = new AntiAlgaeSubsystem();
    public final FloorAlgaeSubsystem floorAlgaeSubsystem = new FloorAlgaeSubsystem();
    public final LightingSubsystem lightingSubsystem = new LightingSubsystem();
    public final VisionSubsystem VisionSubsystem = new VisionSubsystem(drivetrain.getState().Pose);

    private final SendableChooser<Command> autoChooser = new SendableChooser<Command>();

    public final KickAlgae kickAlgae = new KickAlgae(antiAlgaeSubsystem);
    public final IntakeAlgae intakeAlgae = new IntakeAlgae(floorAlgaeSubsystem);
    public final ShootAlgae shootAlgae = new ShootAlgae(floorAlgaeSubsystem);
    public final ShootCoral shootCoral = new ShootCoral(coralSubsystem);
    public final IntakeCoral intakeCoral = new IntakeCoral(coralSubsystem);
    public final CoralWait CoralWait = new CoralWait(coralSubsystem);
    public final VomitCoral vomitCoral = new VomitCoral(coralSubsystem);
    public final ClimberUp climberUp = new ClimberUp(climberSubsystem);
    public final AutoCoral autoAlignLeft = new AutoCoral(VisionSubsystem, drivetrain, "Left");
    public final AutoCoral autoAlignRight = new AutoCoral(VisionSubsystem, drivetrain, "Right");
    public final ElevatorZero zeroElevator = new ElevatorZero(elevatorSubsystem);

    int autoRotateLeft;
    int autoRotateRight;



    public final ProfiledPIDController m_turnController =
        new ProfiledPIDController(
            Constants.kAutoTurnP,
            Constants.kAutoTurnI,
            Constants.kAutoTurnD,
            new TrapezoidProfile.Constraints(
                Constants.kAutoTurnV,
                Constants.kAutoTurnA));

            
    



    public RobotContainer() {

        NamedCommands.registerCommand("IntakeCoral", new IntakeCoral(coralSubsystem)); // To Dylan: Probably dont need a timout here. Command Ends when Intake Prox is ON
        NamedCommands.registerCommand("WaitForCoral", new CoralWait(coralSubsystem));
        NamedCommands.registerCommand("ShootCoral", new ShootCoral(coralSubsystem).withTimeout(.25)); //was .5 end macomb
        NamedCommands.registerCommand("KickAlgae", new KickAlgae(antiAlgaeSubsystem).withTimeout(5));
        NamedCommands.registerCommand("ElevatorIntake", new ElevatorPosition(Constants.elevatorLevel1, elevatorSubsystem).withTimeout(.1));
        NamedCommands.registerCommand("ElevatorL1", new ElevatorPosition(Constants.elevatorLevel1, elevatorSubsystem).withTimeout(.5));
        NamedCommands.registerCommand("ElevatorL2", new ElevatorPosition(Constants.elevatorLevel2, elevatorSubsystem).withTimeout(1));
        NamedCommands.registerCommand("ElevatorL3", new ElevatorPosition(Constants.elevatorLevel3, elevatorSubsystem).withTimeout(.5));
        NamedCommands.registerCommand("ElevatorL4", new ElevatorPosition(Constants.elevatorLevel4, elevatorSubsystem).withTimeout(1.2));
        
        // NamedCommands.registerCommand("AimLeft", new AutoCoral(VisionSubsystem, drivetrain, "Left", 0).withTimeout(1.2));
        // NamedCommands.registerCommand("AimRight", new AutoCoral(VisionSubsystem, drivetrain, "Right", 0).withTimeout(1.2));
         

        //  NamedCommands.registerCommand("AimLeft1", new AutoCoral(VisionSubsystem, drivetrain, "Right", 11).withTimeout(1.2));
        //  NamedCommands.registerCommand("AimRight1", new AutoCoral(VisionSubsystem, drivetrain, "Left", 9).withTimeout(1.2));
        //  NamedCommands.registerCommand("AimLeft2", new AutoCoral(VisionSubsystem, drivetrain, "Right", 6).withTimeout(1.2));
        //  NamedCommands.registerCommand("AimRight2", new AutoCoral(VisionSubsystem, drivetrain, "Left", 8).withTimeout(1.2));
        //  NamedCommands.registerCommand("AimLeft3", new AutoCoral(VisionSubsystem, drivetrain, "Left", 6).withTimeout(1.2));
        //  NamedCommands.registerCommand("AimRight3", new AutoCoral(VisionSubsystem, drivetrain, "Right", 8).withTimeout(1.2));

        NamedCommands.registerCommand("ElevatorAlgaeKicker", new ElevatorPosition(Constants.elevatorCoralKicker, elevatorSubsystem));
        //add auto names here
        configureNamedCommands();

        autoChooser.setDefaultOption("Nothing", Commands.print("No Auto Selected"));
        autoChooser.addOption("New Auto", drivetrain.getAutoPath("New Auto"));
        autoChooser.addOption("DriveForwardLeft", drivetrain.getAutoPath("DriveForwardLeft"));
        autoChooser.addOption("DriveForwardRight", drivetrain.getAutoPath("DriveForwardRight"));
        autoChooser.addOption("Left2L4", drivetrain.getAutoPath("Left2L4"));
        autoChooser.addOption("TestRight2L4", drivetrain.getAutoPath("TestRight2L4"));
        autoChooser.addOption("Right2L4", drivetrain.getAutoPath("Right2L4"));
        autoChooser.addOption("Center1L4+Algae", drivetrain.getAutoPath("Center1L4+Algae"));
        
        SmartDashboard.putData("Auto Mode", autoChooser);


        

        configureBindings();
        elevatorBinds();
        climberBinds();
        antiAlgaeBinds();
        coralShooterBinds();
        algaeIntakeBind();
        getAutonomousCommand();
    
        //musicBind();
        m_turnController.enableContinuousInput(-180, 180);

        
        
    }

    private void configureNamedCommands(){

    }


    private void configureBindings() {

        if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red){
            autoRotateLeft = -135;
            autoRotateRight = -45;
        }
        else{
            autoRotateLeft = 45;
            autoRotateRight = 135;
        }





        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            /*drivetrain.applyRequest(() ->
                drive.withVelocityX(driveRamp.calculate(-driveController.getLeftY() * MaxSpeed)) // Drive forward with negative Y (forward)
                    .withVelocityY(driveRamp.calculate(-driveController.getLeftX() * MaxSpeed)) // Drive left with negative X (left)
                    .withRotationalRate(driveRamp.calculate(-driveController.getRightX() * MaxAngularRate)) // Drive counterclockwise with negative X (left)
            )*/
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-driveController.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        //driveController.a().whileTrue(drivetrain.applyRequest(() -> brake));
        //driveController.b().whileTrue(drivetrain.applyRequest(() ->
        //    point.withModuleDirection(new Rotation2d(-driveController.getLeftY(), -driveController.getLeftX()))
        //));

        driveController.x().whileTrue(autoAlignLeft);
        driveController.b().whileTrue(autoAlignRight);
        

        
        if (Math.abs(driveController.getRightX()) < .2){
            //AutoRotate to Left
            driveController.rightStick().whileTrue(drivetrain.applyRequest(() ->
                drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , autoRotateLeft)) // Drive counterclockwise with negative X (left) was -135 or 30
            ));

                //AutoRotate Right
                driveController.a().whileTrue(drivetrain.applyRequest(() ->
                    drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                            .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                            .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , autoRotateRight)) //was -45 or 150
            
            ));

            /* 
            if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red){ 
                driveController.leftStick().whileTrue(drivetrain.applyRequest(() ->
                drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , 135)) // Drive counterclockwise with negative X (left) was -135
            ));

                driveController.rightStick().whileTrue(drivetrain.applyRequest(() ->
                    drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                            .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                            .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , 45)) //was -45
            
            ));
            }
            else{
                driveController.leftStick().whileTrue(drivetrain.applyRequest(() ->
                    drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                        .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                        .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , 45)) // Drive counterclockwise with negative X (left)
                ));
    
                    driveController.rightStick().whileTrue(drivetrain.applyRequest(() ->
                        drive.withVelocityX(-driveController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                                .withVelocityY(-driveController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                                .withRotationalRate(m_turnController.calculate(drivetrain.getState().Pose.getRotation().getDegrees() , 135))
                
                ));
            }*/
        }
        
        

        driveController.povLeft().whileTrue(drivetrain.applyRequest(() ->
        roboDrive.withVelocityY(.4)
        ));
        driveController.povRight().whileTrue(drivetrain.applyRequest(() ->
            roboDrive.withVelocityY(-.4)
        ));

        // driveController.povUp().whileTrue(drivetrain.applyRequest(() ->
        //     roboDrive.withVelocityY(1.5)
        // ));
        // driveController.povDown().whileTrue(drivetrain.applyRequest(() ->
        //     roboDrive.withVelocityY(-1.5)
        // ));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        //driveController.back().and(driveController.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        //driveController.back().and(driveController.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        //driveController.start().and(driveController.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        //driveController.start().and(driveController.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // reset the field-centric heading on left bumper press
        driveController.back().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));

        // drivetrain.registerTelemetry(logger::telemeterize);
    }

    private void elevatorBinds(){
        gunnerController.a().onTrue(Commands.runOnce(
            () -> {
                /* Safe Mode
                if (Constants.elevatorPosition == Constants.elevatorLevel4){
                    elevatorSubsystem.moveElevator(Constants.elevatorLevel2);
                    Constants.elevatorPosition = Constants.elevatorLevel2;
                    MaxSpeed = MetersPerSecond.of(5.029).in(MetersPerSecond);
                }
                else{
                    elevatorSubsystem.moveElevator(Constants.elevatorLevel1);
                    Constants.elevatorPosition = Constants.elevatorLevel1;
                    MaxSpeed = MetersPerSecond.of(5.029).in(MetersPerSecond);
                }*/
                    elevatorSubsystem.moveElevator(Constants.elevatorLevel1);
                    Constants.elevatorPosition = Constants.elevatorLevel1;
                    MaxSpeed = MetersPerSecond.of(5.029).in(MetersPerSecond);
            }, elevatorSubsystem));
        
        gunnerController.b().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(Constants.elevatorLevel2);
                Constants.elevatorPosition = Constants.elevatorLevel2;
                MaxSpeed = MetersPerSecond.of(5.029).in(MetersPerSecond);
                }, elevatorSubsystem));

        gunnerController.x().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(Constants.elevatorLevel3);
                Constants.elevatorPosition = Constants.elevatorLevel3;
                MaxSpeed = MetersPerSecond.of(3.029).in(MetersPerSecond);
                }, elevatorSubsystem));

        gunnerController.y().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(Constants.elevatorLevel4);
                Constants.elevatorPosition = Constants.elevatorLevel4;
                MaxSpeed = MetersPerSecond.of(3.029).in(MetersPerSecond);
                }, elevatorSubsystem));
        
        gunnerController.start().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(Constants.elevatorCoralKicker);
                Constants.elevatorPosition = Constants.elevatorCoralKicker;
                MaxSpeed = MetersPerSecond.of(3.029).in(MetersPerSecond);
                }, elevatorSubsystem));
        

                //Manual Up
        gunnerController.povUp().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(elevatorSubsystem.getElevatorPosition() + .2);
                }, elevatorSubsystem));

                //Manual down
        gunnerController.povDown().onTrue(Commands.runOnce(
            () -> {
                elevatorSubsystem.moveElevator(elevatorSubsystem.getElevatorPosition() - .2);
                }, elevatorSubsystem));

        //gunnerController.y().whileTrue( new ElevatorUp(elevatorSubsystem));
        //gunnerController.a().whileTrue( new ElevatorDown(elevatorSubsystem));
        gunnerController.back().onTrue(zeroElevator);
        
        
    }

    private void antiAlgaeBinds(){
        gunnerController.leftBumper().whileTrue(kickAlgae);
    }

    private void algaeIntakeBind(){
        driveController.leftBumper().whileTrue(intakeAlgae);
        driveController.rightBumper().whileTrue(shootAlgae);
    }

    private void coralShooterBinds(){

        driveController.rightTrigger().whileTrue(shootCoral);

        //else if (Constants.elevatorPosition != Constants.elevatorLevel4){
        //    driveController.rightTrigger().whileTrue(new ShootCoral(coralSubsystem));
        //}
        
        driveController.leftTrigger().onTrue(intakeCoral);
        driveController.start().whileTrue(vomitCoral);


        
        driveController.y().onTrue(Commands.runOnce(
            () -> {
                coralSubsystem.stop();
                }, coralSubsystem));
    }

    private void climberBinds(){
        gunnerController.povRight().whileTrue( climberUp);
        //gunnerController.leftTrigger().whileTrue( new ClimberDown(climberSubsystem));
    }

    /*private void musicBind(){
        gunnerController.rightBumper().onTrue(new OrchestraStart(elevatorSubsystem, climberSubsystem, drivetrain));
    }*/


    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
