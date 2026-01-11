
package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;

import java.util.List;
import java.util.Optional;

import org.ejml.simple.SimpleMatrix;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

public class VisionSubsystem extends SubsystemBase {
    // Forward Camera

    public AprilTagFieldLayout aprilTagFieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded);
    PhotonCamera cam = new PhotonCamera("april_tag_camera");
    Transform3d robotToCam = new Transform3d(new Translation3d(0.318, 0.127, 0.178), new Rotation3d(0, .31, 0)); // Cam
                                                                                                                   // mounted
                                                                                                                   // facing
                                                                                                                   // forward,
                                                                                                                   // half
                                                                                                                   // a
                                                                                                                   // meter
                                                                                                                   // forward
                                                                                                                   // of
                                                                                                                   // center,
                                                                                                                   // half
                                                                                                                   // a
                                                                                                                   // meter
                                                                                                                   // up
                                                                                                                   // from
                                                                                                                   // center.

    // Construct PhotonPoseEstimator
    PhotonPoseEstimator photonPoseEstimator = new PhotonPoseEstimator(aprilTagFieldLayout,
            PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCam); // was lowest ambiguity

    private Matrix<N3, N1> curStdDevs = VecBuilder.fill(4, 4, 8);
    List<PhotonPipelineResult> results;

    public VisionSubsystem(Pose2d pose) {
        photonPoseEstimator.setLastPose(pose);

        this.results = cam.getAllUnreadResults();

    }

    // Stolen from 3539 2024
    public Matrix<N3, N1> getVisionWeights(double distanceRatio, int numTargets) {
        double targetMultiplier = 1;
        double visionCutOffDistance = 4;
        distanceRatio = 0.1466 * Math.pow(1.6903, distanceRatio);
        if (numTargets == 1) {
            if (distanceRatio > visionCutOffDistance) {
                return new Matrix<N3, N1>(new SimpleMatrix(new double[] { 99999, 99999, 99999 }));
            }
            targetMultiplier = 3;
        }
        Matrix<N3, N1> weights = new Matrix<N3, N1>(new SimpleMatrix(new double[] { distanceRatio * targetMultiplier,
                distanceRatio * targetMultiplier, 3 + 15 * distanceRatio * targetMultiplier }));
        return weights;
    }

    public void getUnreadResults() {
        this.results = cam.getAllUnreadResults();
    }
    

    PhotonPoseEstimator getPoseEstimator() {
        return this.photonPoseEstimator;
    }

    public Optional<EstimatedRobotPose> getEstimatedGlobalPose() {
        if (this.results.isEmpty() == true) {
            return Optional.empty();
        } else {
            return photonPoseEstimator.update(this.results.get(0));
            // return Optional.empty();
        }

    }

    private void updateEstimationStdDevs(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose input. Default to single-tag std devs
            this.curStdDevs = Constants.kSingleTagStdDevs;

        } else {
            // Pose present. Start running Heuristic
            var estStdDevs = Constants.kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            // Precalculation - see how many tags we found, and calculate an
            // average-distance metric
            for (var tgt : targets) {
                var tagPose = photonPoseEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
                if (tagPose.isEmpty())
                    continue;
                numTags++;
                avgDist += tagPose
                        .get()
                        .toPose2d()
                        .getTranslation()
                        .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
            }

            if (numTags == 0) {
                // No tags visible. Default to single-tag std devs
                this.curStdDevs = Constants.kSingleTagStdDevs;
            } else {
                // One or more tags visible, run the full heuristic.
                avgDist /= numTags;
                // Decrease std devs if multiple targets are visible
                if (numTags > 1)
                    estStdDevs = Constants.kMultiTagStdDevs;
                // Increase std devs based on (average) distance
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else
                    estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                this.curStdDevs = estStdDevs;
            }
        }
    }

    /**
     * Returns the latest standard deviations of the estimated pose from {@link
     * #getEstimatedGlobalPose()}, for use with {@link
     * edu.wpi.first.math.estimator.SwerveDrivePoseEstimator
     * SwerveDrivePoseEstimator}. This should
     * only be used when there are targets visible.
     */
    public Matrix<N3, N1> getEstimationStdDevs() {
        return this.curStdDevs;
    }

}