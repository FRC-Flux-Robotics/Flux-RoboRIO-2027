package frc.lib.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Real PhotonVision hardware adapter for {@link VisionIO} that drains 100% of {@link
 * PhotonCamera#getAllUnreadResults()} every cycle, logs full 6-DOF {@code Camera -> Tag} {@link
 * Transform3d}s even when no field layout matches, and feeds gyro heading into {@link
 * PhotonPoseEstimator#addHeadingData(double, Rotation2d)}.
 */
@SuppressWarnings({"deprecation", "removal"})
public class VisionIOPhotonVision implements VisionIO {
  private static final PoseObservation[] EMPTY_POSE_OBS = new PoseObservation[0];
  private static final RawTagObservation[] EMPTY_TAG_OBS = new RawTagObservation[0];
  private static final int[] EMPTY_TAG_IDS = new int[0];

  private final PhotonCamera camera;
  private final PhotonPoseEstimator poseEstimator;
  private final List<PoseObservation> poseObsBuffer = new ArrayList<>();
  private final List<RawTagObservation> tagObsBuffer = new ArrayList<>();
  private final Set<Integer> seenTagIdsBuffer = new HashSet<>();

  public VisionIOPhotonVision(CameraSpec config, AprilTagFieldLayout fieldLayout) {
    camera = new PhotonCamera(config.cameraName());
    Transform3d robotToCamera = VisionIO.toTransform3d(config);
    if (fieldLayout != null) {
      poseEstimator =
          new PhotonPoseEstimator(
              fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCamera);
      poseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
    } else {
      poseEstimator = null;
    }
  }

  @Override
  public void setRobotOrientation(Rotation2d yaw, double yawRateRadPerSec, boolean gyroSeeded) {
    if (poseEstimator == null || yaw == null || !Double.isFinite(yaw.getRadians())) {
      return;
    }
    double nowSec =
        Logger.hasReplaySource() ? (Logger.getTimestamp() / 1_000_000.0) : Timer.getFPGATimestamp();
    if (Double.isFinite(nowSec)) {
      poseEstimator.addHeadingData(nowSec, yaw);
    }
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = camera.isConnected();
    List<PhotonPipelineResult> unreadResults = camera.getAllUnreadResults();
    inputs.framesDrainedThisCycle = unreadResults.size();

    if (unreadResults.isEmpty()) {
      inputs.poseObservations = EMPTY_POSE_OBS;
      inputs.tagObservations = EMPTY_TAG_OBS;
      inputs.tagIds = EMPTY_TAG_IDS;
      return;
    }

    poseObsBuffer.clear();
    tagObsBuffer.clear();
    seenTagIdsBuffer.clear();

    for (PhotonPipelineResult result : unreadResults) {
      if (!result.hasTargets()) {
        continue;
      }
      double frameTimestampSec = result.getTimestampSeconds();

      // Always record raw 6-DOF Camera -> Tag transforms before any field-layout lookup.
      for (PhotonTrackedTarget target : result.getTargets()) {
        int id = target.getFiducialId();
        seenTagIdsBuffer.add(id);
        Transform3d camToTag = target.getBestCameraToTarget();
        if (camToTag == null) {
          camToTag = new Transform3d();
        }
        double dist = camToTag.getTranslation().getNorm();
        tagObsBuffer.add(
            new RawTagObservation(
                id,
                Units.degreesToRadians(target.getYaw()),
                Units.degreesToRadians(target.getPitch()),
                dist,
                target.getPoseAmbiguity(),
                frameTimestampSec,
                camToTag));
      }

      if (poseEstimator != null) {
        Optional<EstimatedRobotPose> estOpt = poseEstimator.update(result);
        if (estOpt.isPresent()) {
          buildPoseObservation(estOpt.get()).ifPresent(poseObsBuffer::add);
        }
      }
    }

    inputs.poseObservations =
        poseObsBuffer.isEmpty() ? EMPTY_POSE_OBS : poseObsBuffer.toArray(new PoseObservation[0]);
    inputs.tagObservations =
        tagObsBuffer.isEmpty() ? EMPTY_TAG_OBS : tagObsBuffer.toArray(new RawTagObservation[0]);
    if (seenTagIdsBuffer.isEmpty()) {
      inputs.tagIds = EMPTY_TAG_IDS;
    } else {
      int[] sorted = new int[seenTagIdsBuffer.size()];
      int idx = 0;
      for (int id : seenTagIdsBuffer) {
        sorted[idx++] = id;
      }
      Arrays.sort(sorted);
      inputs.tagIds = sorted;
    }
  }

  /**
   * Builds a {@link PoseObservation} strictly from {@code est.targetsUsed}, rejecting invalid
   * single-tag ambiguity sentinels ({@code < 0.0} or non-finite) so bad solves never bypass the
   * ambiguity gate.
   */
  public static Optional<PoseObservation> buildPoseObservation(EstimatedRobotPose est) {
    if (est == null
        || est.estimatedPose == null
        || est.targetsUsed == null
        || est.targetsUsed.isEmpty()) {
      return Optional.empty();
    }
    int tagCount = est.targetsUsed.size();
    double totalDist = 0.0;
    for (PhotonTrackedTarget target : est.targetsUsed) {
      Transform3d c2t = target.getBestCameraToTarget();
      if (c2t == null) {
        return Optional.empty();
      }
      double dist = c2t.getTranslation().getNorm();
      if (!Double.isFinite(dist) || dist < 0.0) {
        return Optional.empty();
      }
      totalDist += dist;
    }
    double avgDist = totalDist / tagCount;
    double ambiguity;
    if (tagCount > 1) {
      ambiguity = 0.0;
    } else {
      double rawAmbiguity = est.targetsUsed.get(0).getPoseAmbiguity();
      if (!Double.isFinite(rawAmbiguity) || rawAmbiguity < 0.0) {
        return Optional.empty();
      }
      ambiguity = rawAmbiguity;
    }
    return Optional.of(
        new PoseObservation(
            est.timestampSeconds,
            est.estimatedPose,
            ambiguity,
            tagCount,
            avgDist,
            ObservationType.PHOTONVISION));
  }
}
