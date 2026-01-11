package frc.robot;

import com.ctre.phoenix.led.StrobeAnimation;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

public class Constants {
    public static final int kElevator1ID = 5;
    public static final int kElevator2ID = 6;
    public static final int kElevatorEncoderID = 7;
    public static final int kClimberID = 18;

    public static final int coralShooterID = 6;
    public static final int antiAlgaeID = 5;
    public static final int floorAlgaeID = 4;
    public static final int candleID = 3;

    public static final int[] blueColor = {0, 172, 248};
    public static final int[] grayColor = {135, 135, 135};
    public static final int[] greenColor = {0, 255, 0};
    public static final int[] redColor = {255, 0, 0};

    public static final StrobeAnimation flashBlue = new StrobeAnimation(Constants.blueColor[0], Constants.blueColor[1], Constants.blueColor[2],0, 0.25, 8);
    public static final StrobeAnimation flashGray = new StrobeAnimation(Constants.grayColor[0], Constants.grayColor[1], Constants.grayColor[2], 0, .25, 8);
    public static final StrobeAnimation solidGreen = new StrobeAnimation(Constants.greenColor[0], Constants.greenColor[1], Constants.greenColor[2]);
    public static final StrobeAnimation solidRed = new StrobeAnimation(Constants.redColor[0], Constants.redColor[1], Constants.redColor[2]);

    //wheel size .052 meters
    //current wheel size .051415

    //Elevator pitch Diameter = 1.751 * 2 = carriage mode distance per rotation
    // 5.5 * 2 inches per rotation
    //89.11125:1

    public static final double elevatorFtPerRotation = .916667;
    public static final double climberRatio = 120.15; //was 89.11125

    public static final double climberForwardLimit = 0; // was 225 before Dylan
    public static final double climberReverseLimit = -195; //-190 at kettering

    /* Pre Awesome
    public static final double kElevatorP = 25; //Most Recent:25  7
    public static final double kElevatorI = 0; //Most Recent:0  .1
    public static final double kElevatorD = .72; //Most Recent:.72
    public static final double kElevatorG = 25; //Most Recent:25  Was 28 before Dylan Mode
    public static final double kElevatorV = 3.07; //Most Recent:3.07    .6
    public static final double kElevatorA = .41; //Most Recent:.41     .4
    */

    public static final double kElevatorP = 8.5; //Most Recent:25  7
    public static final double kElevatorI = 0; //Most Recent:0  .1
    public static final double kElevatorD = .1; //Most Recent:.72
    public static final double kElevatorG = 0.48; //Most Recent:25  Was 28 before Dylan Mode
    public static final double kElevatorV = .05; //Most Recent:3.07    .6
    public static final double kElevatorA = 0; //Most Recent:.41     .4

    public static final double kAutoDriveP = 4; 
    public static final double kAutoDriveI = 0; 
    public static final double kAutoDriveD = 0; 
    public static final double kAutoDriveV = 0; //was 1
    public static final double kAutoDriveA = 0; //was .5

    public static final double kAutoTurnP = .05;//.1 works great ****used to
    public static final double kAutoTurnI = 0; 
    public static final double kAutoTurnD = 0; 
    public static final double kAutoTurnV = 0; //was .1
    public static final double kAutoTurnA = 0; //was .5



    public static final double elevatorLevel1 = .03;
    public static final double elevatorLevel2 = .875; //was .6 end States //.775 marc offseason
    public static final double elevatorLevel3 = 2.325; //2.05 end states// Marc Offseason 2.225
    public static final double elevatorLevel4 = 4.615; //was 4.315 end of states
    public static final double elevatorCoralKicker = 3.1; //Coral Kicker

    public static double elevatorPosition;

    public static final double autoAimLeftXOffset = 0.18; //was .27 start macomb // .23 End Of Macomb
    public static final double autoAimRightXOffset = 0.18; 
    public static final double autoAimLeftYOffset = 0.3-.17;  //.3m from center of robot to scoring in y, poles are 12.5" (6.25" from center) apart.
    public static final double autoAimRightYOffset = 0.3+.15875; 

    // The standard deviations of our vision estimated poses, which affect correction rate
        // (Fake values. Experiment and determine estimation noise on an actual robot.)
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
}
