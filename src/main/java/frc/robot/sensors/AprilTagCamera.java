package frc.robot.sensors;

import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.util.KnownLocations;

// a photonvision camera that finds where the robot is from april tags
public class AprilTagCamera extends PhotonCamera {

  // how much to trust a pose: bigger numbers mean trust it less
  private static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(4, 4, 8);
  private static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1);
  private static final Matrix<N3, N1> DONT_TRUST_STD_DEVS = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);

  private static final double MIN_TAG_AREA = 0.15;
  private static final double MAX_AMBIGUITY = 0.2;
  private static final double MAX_SINGLE_TAG_DISTANCE = 4.0; // meters

  private PhotonPoseEstimator estimator;
  private Matrix<N3, N1> stdDevs = SINGLE_TAG_STD_DEVS;

  public AprilTagCamera(String name, Transform3d robotToCam) {
    super(name);
    estimator = new PhotonPoseEstimator(KnownLocations.getFieldLayout(), robotToCam);
  }

  // the newest pose from the camera, or empty if it has none
  public Optional<EstimatedRobotPose> getGlobalPose() {
    Optional<EstimatedRobotPose> pose = Optional.empty();
    for (PhotonPipelineResult result : getAllUnreadResults()) {
      pose = estimator.estimateCoprocMultiTagPose(result);
      if (pose.isEmpty()) {
        pose = estimator.estimateLowestAmbiguityPose(result);
      }
      updateStdDevs(pose, result.getTargets());
    }
    return pose;
  }

  public Matrix<N3, N1> getEstimationStdDevs() {
    return stdDevs;
  }

  // trust more tags more, and trust far away tags less
  private void updateStdDevs(Optional<EstimatedRobotPose> pose, List<PhotonTrackedTarget> targets) {
    stdDevs = SINGLE_TAG_STD_DEVS;
    if (pose.isEmpty()) {
      return;
    }

    int numTags = 0;
    double totalDistance = 0;
    for (PhotonTrackedTarget target : targets) {
      Optional<Pose3d> tagPose = estimator.getFieldTags().getTagPose(target.getFiducialId());
      if (tagPose.isPresent()) {
        numTags++;
        totalDistance += tagPose.get().toPose2d().getTranslation()
            .getDistance(pose.get().estimatedPose.toPose2d().getTranslation());
      }
    }

    if (numTags == 0) {
      return;
    }

    double averageDistance = totalDistance / numTags;
    if (numTags == 1 && averageDistance > MAX_SINGLE_TAG_DISTANCE) {
      stdDevs = DONT_TRUST_STD_DEVS;
      return;
    }

    if (numTags > 1) {
      stdDevs = MULTI_TAG_STD_DEVS;
    }
    stdDevs = stdDevs.times(1 + (averageDistance * averageDistance / 30));
  }

  // true if the pose should not be used: tags too small, or one tag that is unsure
  public boolean rejectUpdate(EstimatedRobotPose pose) {
    List<PhotonTrackedTarget> usedTags = pose.targetsUsed;

    double largestArea = 0.0;
    for (PhotonTrackedTarget tag : usedTags) {
      if (tag.getArea() > largestArea) {
        largestArea = tag.getArea();
      }
    }
    if (largestArea < MIN_TAG_AREA) {
      return true;
    }

    if (usedTags.size() == 1 && usedTags.get(0).getPoseAmbiguity() > MAX_AMBIGUITY) {
      return true;
    }

    return false;
  }
}
