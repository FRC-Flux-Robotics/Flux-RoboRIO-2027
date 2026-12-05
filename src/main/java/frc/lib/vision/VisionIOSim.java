package frc.lib.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Dual-mode simulation adapter for {@link VisionIO}:
 *
 * <ul>
 *   <li><b>PhotonVision {@link VisionSystemSim} optical mode</b> (when constructed with an {@link
 *       AprilTagFieldLayout}, supporting both {@code k2026RebuiltWelded} and custom {@code
 *       apriltags.csv} layouts): renders pinhole AprilTag projections with configurable motion-blur
 *       dropout probability/velocity thresholds and {@code +/-1 deg} pitch perturbations, logging
 *       both solved poses and raw 6-DOF {@code Camera -> Tag} {@link Transform3d}s.
 *   <li><b>Deterministic synthetic raycaster mode</b> (legacy 2-arg constructor {@link
 *       #VisionIOSim(CameraSpec, Supplier)}): preserves fast headless unit-test behavior with mount
 *       perturbation and multi-frame queue bursts.
 * </ul>
 */
@SuppressWarnings({"deprecation", "removal"})
public class VisionIOSim implements VisionIO, AutoCloseable {
  public static final double DEFAULT_MOTION_BLUR_LINEAR_THRESHOLD_MPS = 2.5;
  public static final double DEFAULT_MOTION_BLUR_OMEGA_THRESHOLD_RAD_PER_SEC = 1.5;

  private static final PoseObservation[] EMPTY_POSE_OBS = new PoseObservation[0];
  private static final RawTagObservation[] EMPTY_TAG_OBS = new RawTagObservation[0];
  private static final int[] EMPTY_TAG_IDS = new int[0];
  private static final AtomicInteger SIM_CAMERA_INSTANCE_SEQ = new AtomicInteger(0);
  private static final Map<String, PooledPhotonCamera> SHARED_SIM_CAMERAS =
      new ConcurrentHashMap<>();

  private record PooledPhotonCamera(
      String baseName, PhotonCamera camera, PhotonCameraSim cameraSim, SimCameraProperties props) {}

  private static final Translation2d[] DEFAULT_SHOP_WALL_TAGS =
      new Translation2d[] {
        new Translation2d(2.45, 0.40),
        new Translation2d(2.45, -0.40),
        new Translation2d(-2.45, 0.00),
        new Translation2d(0.00, 1.45)
      };

  private final CameraSpec config;
  private final Supplier<Pose2d> robotPoseSupplier;
  private final Supplier<ChassisSpeeds> chassisSpeedsSupplier;
  private final Transform3d calibratedRobotToCam;
  private final boolean usePhotonVisionSim;
  private final VisionSystemSim visionSystemSim;
  private final PooledPhotonCamera pooledCamera;
  private final PhotonCamera photonCamera;
  private final PhotonCameraSim cameraSim;
  private final SimCameraProperties simCameraProps;
  private final PhotonPoseEstimator poseEstimator;
  private final Random rng;
  private boolean closed = false;

  private final List<PoseObservation> poseObsBuffer = new ArrayList<>();
  private final List<RawTagObservation> tagObsBuffer = new ArrayList<>();
  private final Set<Integer> seenTagIdsBuffer = new HashSet<>();

  private Transform3d mountErrorPerturbation = new Transform3d();
  private double pitchPerturbationMaxDeg = 0.0;
  private double pitchBiasDeg = 0.0;
  private double motionBlurDropoutProbability = 0.0;
  private double motionBlurLinearThresholdMps = DEFAULT_MOTION_BLUR_LINEAR_THRESHOLD_MPS;
  private double motionBlurOmegaThresholdRadPerSec =
      DEFAULT_MOTION_BLUR_OMEGA_THRESHOLD_RAD_PER_SEC;

  private int framesPerCycle = 2;
  private int visibleTagCount = 2;
  private double avgTagDistMeters = 2.6;
  private double singleTagAmbiguity = 0.08;
  private boolean syntheticTagOverride = false;
  private ObservationType observationType = ObservationType.MEGATAG_1;
  private double lastUpdateNowSec = Double.NaN;

  /** Legacy deterministic synthetic raycaster constructor for fast headless tests. */
  public VisionIOSim(CameraSpec config, Supplier<Pose2d> robotPoseSupplier) {
    this.config = config;
    this.robotPoseSupplier = robotPoseSupplier;
    this.chassisSpeedsSupplier = ChassisSpeeds::new;
    this.calibratedRobotToCam = VisionIO.toTransform3d(config);
    this.usePhotonVisionSim = false;
    this.visionSystemSim = null;
    this.pooledCamera = null;
    this.photonCamera = null;
    this.cameraSim = null;
    this.simCameraProps = null;
    this.poseEstimator = null;
    this.rng = new Random(10413L);
  }

  /**
   * Optical PhotonVision {@link VisionSystemSim} constructor backed by any {@link
   * AprilTagFieldLayout}.
   */
  public VisionIOSim(
      CameraSpec config, Supplier<Pose2d> robotPoseSupplier, AprilTagFieldLayout fieldLayout) {
    this(config, robotPoseSupplier, ChassisSpeeds::new, fieldLayout, null, 10413L);
  }

  /**
   * Optical PhotonVision {@link VisionSystemSim} constructor with chassis speed coupling for
   * motion-blur dropout simulation.
   */
  public VisionIOSim(
      CameraSpec config,
      Supplier<Pose2d> robotPoseSupplier,
      Supplier<ChassisSpeeds> chassisSpeedsSupplier,
      AprilTagFieldLayout fieldLayout) {
    this(config, robotPoseSupplier, chassisSpeedsSupplier, fieldLayout, null, 10413L);
  }

  /**
   * Full PhotonVision {@link VisionSystemSim} constructor supporting a shared {@link
   * VisionSystemSim} instance and deterministic random seed.
   */
  public VisionIOSim(
      CameraSpec config,
      Supplier<Pose2d> robotPoseSupplier,
      Supplier<ChassisSpeeds> chassisSpeedsSupplier,
      AprilTagFieldLayout fieldLayout,
      VisionSystemSim sharedVisionSim,
      long randomSeed) {
    if (config == null) {
      throw new IllegalArgumentException("VisionIOSim CameraSpec must not be null");
    }
    if (robotPoseSupplier == null) {
      throw new IllegalArgumentException("VisionIOSim robotPoseSupplier must not be null");
    }
    if (fieldLayout == null) {
      throw new IllegalArgumentException(
          "VisionIOSim optical mode requires a non-null AprilTagFieldLayout");
    }
    this.config = config;
    this.robotPoseSupplier = robotPoseSupplier;
    this.chassisSpeedsSupplier =
        (chassisSpeedsSupplier != null) ? chassisSpeedsSupplier : ChassisSpeeds::new;
    this.calibratedRobotToCam = VisionIO.toTransform3d(config);
    this.usePhotonVisionSim = true;
    this.rng = new Random(randomSeed);

    this.visionSystemSim =
        (sharedVisionSim != null)
            ? sharedVisionSim
            : new VisionSystemSim("FluxSim-" + config.cameraName());
    if (sharedVisionSim == null) {
      this.visionSystemSim.addAprilTags(fieldLayout);
    }

    this.pooledCamera = borrowPooledCamera(config.cameraName(), fieldLayout, randomSeed);
    this.simCameraProps = this.pooledCamera.props();
    this.photonCamera = this.pooledCamera.camera();
    this.cameraSim = this.pooledCamera.cameraSim();
    this.photonCamera.getAllUnreadResults();
    this.visionSystemSim.addCamera(this.cameraSim, this.calibratedRobotToCam);

    this.poseEstimator =
        new PhotonPoseEstimator(
            fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, this.calibratedRobotToCam);
    this.poseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
  }

  private static PooledPhotonCamera borrowPooledCamera(
      String baseName, AprilTagFieldLayout fieldLayout, long randomSeed) {
    PooledPhotonCamera shared =
        SHARED_SIM_CAMERAS.computeIfAbsent(
            baseName,
            name -> {
              SimCameraProperties props = new SimCameraProperties();
              props.setRandomSeed(randomSeed);
              props.setCalibration(1280, 800, Rotation2d.fromDegrees(75.0));
              props.setCalibError(0.25, 0.08);
              props.setFPS(60.0);
              props.setAvgLatencyMs(18.0);
              props.setLatencyStdDevMs(4.0);

              String uniqueName = name + "-sim" + SIM_CAMERA_INSTANCE_SEQ.incrementAndGet();
              PhotonCamera camera = new PhotonCamera(uniqueName);
              PhotonCameraSim sim = new PhotonCameraSim(camera, props, fieldLayout);
              sim.enableRawStream(false);
              sim.enableProcessedStream(false);
              sim.enableDrawWireframe(false);
              return new PooledPhotonCamera(name, camera, sim, props);
            });
    synchronized (shared) {
      shared.props().setRandomSeed(randomSeed);
      shared.camera().getAllUnreadResults();
    }
    return shared;
  }

  public CameraSpec getConfig() {
    return config;
  }

  public boolean isUsingPhotonVisionSim() {
    return usePhotonVisionSim;
  }

  public VisionSystemSim getVisionSystemSim() {
    return visionSystemSim;
  }

  @Override
  public void setRobotOrientation(Rotation2d yaw, double yawRateRadPerSec, boolean gyroSeeded) {
    observationType = gyroSeeded ? ObservationType.MEGATAG_2 : ObservationType.MEGATAG_1;
    if (usePhotonVisionSim
        && poseEstimator != null
        && yaw != null
        && Double.isFinite(yaw.getRadians())) {
      poseEstimator.addHeadingData(Timer.getFPGATimestamp(), yaw);
    }
  }

  /** Injects a physical mount error (e.g., +12 cm bent camera bracket) for simulation tests. */
  public void setMountErrorPerturbation(Transform3d perturbation) {
    mountErrorPerturbation = (perturbation != null) ? perturbation : new Transform3d();
  }

  /**
   * Enables symmetric per-frame random pitch perturbation in {@code [-maxAbsPitchDeg,
   * +maxAbsPitchDeg]} (e.g., {@code 1.0 deg} for {@code +/-1 deg} camera bracket vibration).
   */
  public void setPitchPerturbationDeg(double maxAbsPitchDeg) {
    this.pitchPerturbationMaxDeg =
        Double.isFinite(maxAbsPitchDeg) ? Math.max(0.0, maxAbsPitchDeg) : 0.0;
  }

  /** Applies a static physical pitch bias error in degrees (e.g., {@code +1.0 deg}). */
  public void setPitchBiasDeg(double pitchBiasDeg) {
    this.pitchBiasDeg = Double.isFinite(pitchBiasDeg) ? pitchBiasDeg : 0.0;
  }

  /**
   * Configures motion-blur frame dropout probability triggered whenever chassis linear speed or yaw
   * rate exceeds the configured thresholds.
   */
  public void setMotionBlurConfig(
      double dropoutProbability, double linearThresholdMps, double omegaThresholdRadPerSec) {
    this.motionBlurDropoutProbability =
        Double.isFinite(dropoutProbability) ? MathUtil.clamp(dropoutProbability, 0.0, 1.0) : 0.0;
    if (Double.isFinite(linearThresholdMps) && linearThresholdMps >= 0.0) {
      this.motionBlurLinearThresholdMps = linearThresholdMps;
    }
    if (Double.isFinite(omegaThresholdRadPerSec) && omegaThresholdRadPerSec >= 0.0) {
      this.motionBlurOmegaThresholdRadPerSec = omegaThresholdRadPerSec;
    }
  }

  public void setFramesPerCycle(int framesPerCycle) {
    this.framesPerCycle = Math.max(0, framesPerCycle);
  }

  public void setVisibleTagSimulation(
      int visibleTagCount, double avgTagDistMeters, double singleTagAmbiguity) {
    this.visibleTagCount = Math.max(0, visibleTagCount);
    this.avgTagDistMeters = Math.max(0.3, avgTagDistMeters);
    this.singleTagAmbiguity = singleTagAmbiguity;
    this.syntheticTagOverride = true;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    if (shouldDropForMotionBlur()) {
      inputs.connected = true;
      inputs.framesDrainedThisCycle = 0;
      inputs.poseObservations = EMPTY_POSE_OBS;
      inputs.tagObservations = EMPTY_TAG_OBS;
      inputs.tagIds = EMPTY_TAG_IDS;
      return;
    }
    if (usePhotonVisionSim && !syntheticTagOverride) {
      updateOpticalPhotonInputs(inputs);
    } else {
      updateSyntheticInputs(inputs);
    }
  }

  private boolean shouldDropForMotionBlur() {
    if (motionBlurDropoutProbability <= 0.0) {
      return false;
    }
    ChassisSpeeds speeds = chassisSpeedsSupplier.get();
    if (speeds == null) {
      return false;
    }
    double linSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double omegaAbs = Math.abs(speeds.omegaRadiansPerSecond);
    if (linSpeed >= motionBlurLinearThresholdMps || omegaAbs >= motionBlurOmegaThresholdRadPerSec) {
      return rng.nextDouble() < motionBlurDropoutProbability;
    }
    return false;
  }

  private double sampleTotalPitchErrorRad() {
    double randomDeg =
        (pitchPerturbationMaxDeg > 0.0)
            ? ((rng.nextDouble() * 2.0 - 1.0) * pitchPerturbationMaxDeg)
            : 0.0;
    return Units.degreesToRadians(pitchBiasDeg + randomDeg);
  }

  private void updateOpticalPhotonInputs(VisionIOInputs inputs) {
    inputs.connected = true;
    Pose2d truePose2d = robotPoseSupplier.get();
    if (truePose2d == null) {
      inputs.framesDrainedThisCycle = 0;
      inputs.poseObservations = EMPTY_POSE_OBS;
      inputs.tagObservations = EMPTY_TAG_OBS;
      inputs.tagIds = EMPTY_TAG_IDS;
      return;
    }
    Pose3d truePose3d = new Pose3d(truePose2d);

    double pitchErrorRad = sampleTotalPitchErrorRad();
    Rotation3d perturbedRot =
        calibratedRobotToCam
            .getRotation()
            .plus(mountErrorPerturbation.getRotation())
            .plus(new Rotation3d(0.0, pitchErrorRad, 0.0));
    Transform3d physicalRobotToCam =
        new Transform3d(
            calibratedRobotToCam.getTranslation().plus(mountErrorPerturbation.getTranslation()),
            perturbedRot);

    List<PhotonPipelineResult> results;
    synchronized (pooledCamera) {
      visionSystemSim.adjustCamera(cameraSim, physicalRobotToCam);
      Pose3d cameraPose = truePose3d.transformBy(physicalRobotToCam);
      List<VisionTargetSim> targets = new ArrayList<>(visionSystemSim.getVisionTargets());
      double latencyMs = simCameraProps.estLatencyMs();
      PhotonPipelineResult direct = cameraSim.process(latencyMs, cameraPose, targets);
      double nowSec = Timer.getFPGATimestamp();
      double wallDeltaSec =
          Double.isNaN(lastUpdateNowSec) ? 0.020 : Math.max(0.0, nowSec - lastUpdateNowSec);
      lastUpdateNowSec = nowSec;
      double effectiveLatencySec = Math.min(latencyMs / 1000.0, Math.max(1e-4, wallDeltaSec * 0.5));
      long captureMicros = Math.max(0L, Math.round((nowSec - effectiveLatencySec) * 1.0e6));
      direct.metadata.captureTimestampMicros = captureMicros;
      direct.metadata.publishTimestampMicros = Math.max(captureMicros, Math.round(nowSec * 1.0e6));
      results = List.of(direct);
    }

    poseObsBuffer.clear();
    tagObsBuffer.clear();
    seenTagIdsBuffer.clear();

    for (PhotonPipelineResult result : results) {
      if (!result.hasTargets()) {
        continue;
      }
      double frameTs = result.getTimestampSeconds();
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
                frameTs,
                camToTag));
      }

      Optional<EstimatedRobotPose> estOpt = poseEstimator.update(result);
      if (estOpt.isPresent()) {
        VisionIOPhotonVision.buildPoseObservation(estOpt.get()).ifPresent(poseObsBuffer::add);
      }
    }

    inputs.framesDrainedThisCycle = results.size();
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

  private void updateSyntheticInputs(VisionIOInputs inputs) {
    inputs.connected = true;
    if (visibleTagCount <= 0 || framesPerCycle <= 0) {
      inputs.framesDrainedThisCycle = 0;
      inputs.poseObservations = EMPTY_POSE_OBS;
      inputs.tagObservations = EMPTY_TAG_OBS;
      inputs.tagIds = EMPTY_TAG_IDS;
      return;
    }

    Pose2d trueRobotPose2d = robotPoseSupplier.get();
    Pose3d trueRobotPose3d = new Pose3d(trueRobotPose2d);

    Translation3d errTrans = mountErrorPerturbation.getTranslation();
    Rotation3d errRot =
        mountErrorPerturbation
            .getRotation()
            .plus(new Rotation3d(0.0, sampleTotalPitchErrorRad(), 0.0));
    Pose3d measuredRobotPose =
        new Pose3d(
            trueRobotPose3d.getTranslation().plus(errTrans),
            trueRobotPose3d.getRotation().plus(errRot));

    double nowSec = Timer.getFPGATimestamp();
    double wallDeltaSec =
        Double.isNaN(lastUpdateNowSec) ? 0.020 : Math.max(0.0, nowSec - lastUpdateNowSec);
    lastUpdateNowSec = nowSec;
    double interFrameStepSec =
        (framesPerCycle > 1)
            ? Math.min(0.011, Math.max(1e-5, (wallDeltaSec * 0.8) / (framesPerCycle - 1)))
            : 0.0;
    PoseObservation[] poseObs = new PoseObservation[framesPerCycle];
    double ambiguity = (visibleTagCount == 1) ? singleTagAmbiguity : 0.02;

    for (int f = 0; f < framesPerCycle; f++) {
      double frameTs = Math.max(0.0, nowSec - (framesPerCycle - 1 - f) * interFrameStepSec);
      poseObs[f] =
          new PoseObservation(
              frameTs,
              measuredRobotPose,
              ambiguity,
              visibleTagCount,
              avgTagDistMeters,
              observationType);
    }

    int tagCount = Math.min(visibleTagCount, DEFAULT_SHOP_WALL_TAGS.length);
    RawTagObservation[] rawTags = new RawTagObservation[tagCount];
    int[] tagIds = new int[tagCount];
    Rotation2d camYaw =
        trueRobotPose2d
            .getRotation()
            .plus(new Rotation2d(calibratedRobotToCam.getRotation().getZ()));
    for (int i = 0; i < tagCount; i++) {
      tagIds[i] = i + 1;
      Translation2d rel = DEFAULT_SHOP_WALL_TAGS[i].minus(trueRobotPose2d.getTranslation());
      double dist = Math.max(0.2, rel.getNorm());
      double txRad = new Rotation2d(rel.getX(), rel.getY()).minus(camYaw).getRadians();
      Transform3d camToTag =
          new Transform3d(
              new Translation3d(dist * Math.cos(txRad), dist * Math.sin(txRad), 0.0),
              new Rotation3d(0.0, 0.0, Math.PI - txRad));
      rawTags[i] = new RawTagObservation(tagIds[i], txRad, 0.0, dist, ambiguity, nowSec, camToTag);
    }

    inputs.framesDrainedThisCycle = framesPerCycle;
    inputs.poseObservations = poseObs;
    inputs.tagObservations = rawTags;
    inputs.tagIds = tagIds;
  }

  @Override
  public void close() {
    if (closed) {
      return;
    }
    closed = true;
    if (visionSystemSim != null && cameraSim != null) {
      try {
        visionSystemSim.removeCamera(cameraSim);
      } catch (RuntimeException ignored) {
        // Ignore teardown races if shared VisionSystemSim already detached the camera.
      }
    }
    if (pooledCamera != null) {
      synchronized (pooledCamera) {
        pooledCamera.camera().getAllUnreadResults();
      }
    }
  }
}
