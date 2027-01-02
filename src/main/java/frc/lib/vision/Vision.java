package frc.lib.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.vision.VisionIO.ObservationType;
import frc.lib.vision.VisionIO.PoseObservation;
import frc.lib.vision.VisionIO.RawTagObservation;
import frc.lib.vision.VisionIO.VisionIOInputs;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Multi-camera AprilTag vision subsystem that drains the entire unread frame queue from ALL cameras
 * every cycle (zero round-robin), computes quadratic {@code 0.01 * d^2 / N^2} covariance, enforces
 * finite-value, {@code 0.30 s} peak yaw-rate ({@code 1.6 rad/s}), {@code 5 deg} tilt, {@code 2.0 s}
 * auto-start ignore, and timestamp freshness gates, checks {@link FieldFrame} bounds, guards
 * blackout re-entry covariance, and quarantines bent camera mounts via {@link FaultSupervisor}.
 */
public class Vision extends SubsystemBase {
  public static final double MAX_AMBIGUITY = 0.30;
  public static final double MAX_Z_ERROR_METERS = 0.75;
  public static final double FIELD_MARGIN_METERS = 0.50;
  public static final double LINEAR_STD_DEV_BASELINE = 0.01;
  public static final double ANGULAR_STD_DEV_BASELINE = 0.06;
  public static final double MIN_AVG_TAG_DIST_METERS = 0.25;
  public static final double MIN_LINEAR_STD_DEV_METERS = 0.01;
  public static final double MIN_ANGULAR_STD_DEV_RAD = 0.05;
  public static final double QUARANTINE_STDDEV_MULTIPLIER = 5.0;
  public static final double BLACKOUT_REENTRY_STDDEV_MULTIPLIER = 2.5;
  public static final int BLACKOUT_REENTRY_FRAMES = 5;
  public static final double MAX_CONSENSUS_PAIR_DT_SEC = 0.015;

  /** Spectrum 3847 + 6328-2026 vision motion and timing rejection gates. */
  public static final double MAX_YAW_RATE_RAD_PER_SEC = 1.6;

  public static final double YAW_RATE_LOOKBACK_SEC = 0.31;
  public static final double MAX_VISION_TILT_RAD = Math.toRadians(5.0);
  public static final double MAX_ODOMETRY_TILT_RAD = Math.toRadians(25.0);
  public static final double MAX_OBS_AGE_SEC = 1.0;
  public static final double MAX_OBS_FUTURE_SEC = 0.05;
  public static final double AUTO_START_VISION_IGNORE_SEC = 2.0;
  public static final String VISION_ENABLED_NT_KEY = "/SmartDashboard/Vision/Enabled";

  private static final int YAW_HISTORY_CAPACITY = 64;
  private static final RawTagObservation[] EMPTY_RAW_TAGS = new RawTagObservation[0];

  @FunctionalInterface
  public interface VisionConsumer {
    void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs,
        boolean trustedForFreshness);
  }

  private final VisionConsumer consumer;
  private final VisionIO[] ios;
  private final VisionIOInputs[] inputs;
  private final String[] cameraLogKeys;
  private final Pose2d[] latestCameraPose;
  private final double[] latestCameraPoseTimestampSec;
  private final double[] scratchPeerDistances;
  private final boolean[] scratchWasQuarantined;
  private final CameraSpec[] configs;
  private final FaultSupervisor faultSupervisor;
  private final Supplier<FieldFrame> fieldFrameSupplier;
  private final LoggedNetworkBoolean visionEnabledInput;

  private final double[] yawSampleTimestamps = new double[YAW_HISTORY_CAPACITY];
  private final double[] yawSampleAbsRates = new double[YAW_HISTORY_CAPACITY];
  private int yawSampleWriteIdx = 0;
  private int yawSampleCount = 0;

  private boolean twoCameraTieActive = false;
  private boolean wasInTagBlackout = false;
  private int blackoutReentryFramesRemaining = 0;
  private double latestTiltRad = 0.0;
  private boolean wasAutonomousEnabled = false;
  private double autoEnableStartSec = -1.0;

  private int totalFramesDrained = 0;
  private int acceptedObservations = 0;
  private int yawTrustedObservationCount = 0;
  private int rejectedObservations = 0;
  private int rejectedByMotionGate = 0;
  private double lastTagSightTimestampSec = 0.0;
  private double lastPeriodicTimestampSec = Double.NaN;
  private Pose2d latestAcceptedPose = null;
  private Pose2d latestYawTrustedPose = null;
  private double latestYawTrustedTimestampSec = Double.NaN;

  public Vision(
      VisionConsumer consumer,
      FaultSupervisor faultSupervisor,
      CameraSpec[] configs,
      VisionIO... ios) {
    this(consumer, faultSupervisor, FieldPositions::getActiveFrame, configs, ios);
  }

  public Vision(
      VisionConsumer consumer,
      FaultSupervisor faultSupervisor,
      FieldFrame fieldFrame,
      CameraSpec[] configs,
      VisionIO... ios) {
    this(
        consumer,
        faultSupervisor,
        (fieldFrame != null) ? () -> fieldFrame : FieldPositions::getActiveFrame,
        configs,
        ios);
  }

  public Vision(
      VisionConsumer consumer,
      FaultSupervisor faultSupervisor,
      Supplier<FieldFrame> fieldFrameSupplier,
      CameraSpec[] configs,
      VisionIO... ios) {
    if (configs == null || ios == null || configs.length != ios.length) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("CameraSpec count must match VisionIO count");
    }
    this.consumer = consumer;
    this.faultSupervisor = faultSupervisor;
    this.fieldFrameSupplier =
        (fieldFrameSupplier != null) ? fieldFrameSupplier : FieldPositions::getActiveFrame;
    this.configs = configs;
    this.ios = ios;
    this.inputs = new VisionIOInputs[ios.length];
    this.cameraLogKeys = new String[ios.length];
    this.latestCameraPose = new Pose2d[ios.length];
    this.latestCameraPoseTimestampSec = new double[ios.length];
    Arrays.fill(this.latestCameraPoseTimestampSec, Double.NaN);
    this.scratchPeerDistances = new double[Math.max(1, ios.length)];
    this.scratchWasQuarantined = new boolean[ios.length];
    this.visionEnabledInput = new LoggedNetworkBoolean(VISION_ENABLED_NT_KEY, true);
    for (int i = 0; i < ios.length; i++) {
      this.inputs[i] = new VisionIOInputs();
      this.cameraLogKeys[i] = "Vision/Camera" + i;
    }
  }

  /** Enables or disables feeding vision measurements to pose estimation (active in Competition). */
  public void setVisionEnabled(boolean enabled) {
    visionEnabledInput.set(enabled);
    visionEnabledInput.periodic();
  }

  public boolean isVisionEnabled() {
    return visionEnabledInput.get();
  }

  /** Returns AdvantageKit Logger timestamp in seconds when active, else WPILib FPGA time. */
  public static double currentTimestampSec() {
    long loggerTimestampUs = Logger.getTimestamp();
    return (loggerTimestampUs > 0L) ? (loggerTimestampUs / 1_000_000.0) : Timer.getFPGATimestamp();
  }

  @Override
  public void periodic() {
    periodicAtTimestamp(currentTimestampSec());
  }

  /**
   * Executes one vision cycle at an explicit timestamp ({@code nowSec}), enabling deterministic
   * {@code WPILOGReader} replay verification without mutating global HAL simulation hooks.
   */
  public void periodicAtTimestamp(double nowSec) {
    lastPeriodicTimestampSec = nowSec;
    FieldFrame activeFrame = fieldFrameSupplier.get();
    boolean autoEnabled = DriverStation.isAutonomous() && DriverStation.isEnabled();
    if (autoEnabled && !wasAutonomousEnabled) {
      autoEnableStartSec = nowSec;
    }
    wasAutonomousEnabled = autoEnabled;
    boolean inAutoStartIgnoreWindow =
        autoEnabled
            && autoEnableStartSec >= 0.0
            && (nowSec - autoEnableStartSec) < AUTO_START_VISION_IGNORE_SEC;

    int totalVisibleTags = 0;
    int rawTagObsCount = 0;

    for (int camIdx = 0; camIdx < ios.length; camIdx++) {
      latestCameraPose[camIdx] = null;
      latestCameraPoseTimestampSec[camIdx] = Double.NaN;
      ios[camIdx].updateInputs(inputs[camIdx]);
      Logger.processInputs(cameraLogKeys[camIdx], inputs[camIdx]);
      totalFramesDrained += inputs[camIdx].framesDrainedThisCycle;
      totalVisibleTags += inputs[camIdx].tagIds.length;
      rawTagObsCount += inputs[camIdx].tagObservations.length;
    }

    boolean tagBlackout = false;
    if (faultSupervisor != null) {
      tagBlackout = faultSupervisor.updateTagVisibility(totalVisibleTags);
      if (wasInTagBlackout && !tagBlackout && totalVisibleTags > 0) {
        blackoutReentryFramesRemaining = BLACKOUT_REENTRY_FRAMES;
      }
      wasInTagBlackout = tagBlackout;
    }
    Logger.recordOutput("Vision/TagBlackout", tagBlackout);
    Logger.recordOutput("Vision/BlackoutReentryActive", blackoutReentryFramesRemaining > 0);
    Logger.recordOutput("Vision/RawTagObservationCount", rawTagObsCount);

    double peakYawRateRadPerSec = getRecentPeakYawRateRadPerSec(nowSec);
    boolean visionEnabled = isVisionEnabled();
    Logger.recordOutput("Vision/Enabled", visionEnabled);

    twoCameraTieActive = false;
    if (!visionEnabled) {
      latestAcceptedPose = null;
      latestYawTrustedPose = null;
      Logger.recordOutput("Vision/TwoCameraDisagreement", false);
      Logger.recordOutput("Vision/TotalFramesDrained", totalFramesDrained);
      Logger.recordOutput("Vision/AcceptedObservations", acceptedObservations);
      Logger.recordOutput("Vision/RejectedObservations", rejectedObservations);
      Logger.recordOutput("Vision/RejectedByMotionGate", rejectedByMotionGate);
      Logger.recordOutput("Vision/RecentPeakYawRateRadPerSec", peakYawRateRadPerSec);
      return;
    }

    boolean motionGateTripped =
        inAutoStartIgnoreWindow
            || peakYawRateRadPerSec > MAX_YAW_RATE_RAD_PER_SEC
            || Math.abs(latestTiltRad) > MAX_VISION_TILT_RAD;

    // Populate per-camera consensus poses strictly from post-filter accepted observations.
    for (int camIdx = 0; camIdx < ios.length; camIdx++) {
      for (PoseObservation obs : inputs[camIdx].poseObservations) {
        if (passesObservationGates(obs, nowSec, motionGateTripped, activeFrame)
            && (latestCameraPose[camIdx] == null
                || obs.timestampSec() >= latestCameraPoseTimestampSec[camIdx])) {
          latestCameraPose[camIdx] = obs.robotPose().toPose2d();
          latestCameraPoseTimestampSec[camIdx] = obs.timestampSec();
        }
      }
    }

    if (faultSupervisor != null) {
      auditInterCameraConsensus(latestCameraPose);
    }

    boolean allCamerasQuarantined = faultSupervisor != null && ios.length >= 2;
    if (allCamerasQuarantined) {
      for (int k = 0; k < ios.length; k++) {
        if (!faultSupervisor.isCameraQuarantined(k)) {
          allCamerasQuarantined = false;
          break;
        }
      }
    }
    if (twoCameraTieActive || allCamerasQuarantined) {
      latestAcceptedPose = null;
      latestYawTrustedPose = null;
    }

    for (int camIdx = 0; camIdx < ios.length; camIdx++) {
      double camScalar = configs[camIdx].stdDevScalar();
      boolean quarantined = faultSupervisor != null && faultSupervisor.isCameraQuarantined(camIdx);
      boolean degradedConsensus = quarantined || twoCameraTieActive;
      double degradedMultiplier = degradedConsensus ? QUARANTINE_STDDEV_MULTIPLIER : 1.0;

      for (PoseObservation obs : inputs[camIdx].poseObservations) {
        if (!isFinitePoseObservation(obs)) {
          rejectedObservations++;
          continue;
        }
        double obsTs = obs.timestampSec();
        boolean staleOrFuture = isStaleOrFuture(obsTs, nowSec);
        if (motionGateTripped || staleOrFuture) {
          if (motionGateTripped) {
            rejectedByMotionGate++;
          }
          rejectedObservations++;
          continue;
        }

        if (failsQualityOrFieldGates(obs, activeFrame)) {
          rejectedObservations++;
          continue;
        }

        Pose2d pose2d = obs.robotPose().toPose2d();
        acceptedObservations++;
        if (!quarantined) {
          lastTagSightTimestampSec = Math.max(lastTagSightTimestampSec, obsTs);
        }
        if (!degradedConsensus) {
          latestAcceptedPose = pose2d;
        }

        double reentryMultiplier = 1.0;
        if (blackoutReentryFramesRemaining > 0) {
          reentryMultiplier = BLACKOUT_REENTRY_STDDEV_MULTIPLIER;
          blackoutReentryFramesRemaining--;
        }

        double tagCount = Math.max(1, obs.tagCount());
        double clampedDist = Math.max(MIN_AVG_TAG_DIST_METERS, obs.avgTagDistMeters());
        double stdDevFactor = (clampedDist * clampedDist) / (tagCount * tagCount);
        double totalMultiplier = degradedMultiplier * reentryMultiplier;
        // Apply quarantine/tie/re-entry de-weighting AFTER nominal floors so close-range multi-tag
        // frames never collapse back to 1x nominal covariance.
        double linearStdDev =
            Math.max(MIN_LINEAR_STD_DEV_METERS, LINEAR_STD_DEV_BASELINE * stdDevFactor * camScalar)
                * totalMultiplier;
        boolean trustYaw =
            obs.type() != ObservationType.MEGATAG_2
                && !(obs.type() == ObservationType.PHOTONVISION && obs.tagCount() <= 1);
        if (trustYaw && !degradedConsensus) {
          latestYawTrustedPose = pose2d;
          latestYawTrustedTimestampSec = obsTs;
          yawTrustedObservationCount++;
        }
        double angularStdDev =
            trustYaw
                ? Math.max(
                        MIN_ANGULAR_STD_DEV_RAD,
                        ANGULAR_STD_DEV_BASELINE * stdDevFactor * camScalar)
                    * totalMultiplier
                : Double.POSITIVE_INFINITY;

        consumer.accept(
            pose2d,
            obsTs,
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev),
            !quarantined);
      }
    }

    Logger.recordOutput("Vision/TwoCameraDisagreement", twoCameraTieActive);
    Logger.recordOutput("Vision/TotalFramesDrained", totalFramesDrained);
    Logger.recordOutput("Vision/AcceptedObservations", acceptedObservations);
    Logger.recordOutput("Vision/RejectedObservations", rejectedObservations);
    Logger.recordOutput("Vision/RejectedByMotionGate", rejectedByMotionGate);
    Logger.recordOutput("Vision/RecentPeakYawRateRadPerSec", peakYawRateRadPerSec);
  }

  private static boolean isStaleOrFuture(double obsTs, double nowSec) {
    return obsTs < 0.0
        || (obsTs - nowSec) > MAX_OBS_FUTURE_SEC
        || (nowSec > MAX_OBS_AGE_SEC && (nowSec - obsTs) > MAX_OBS_AGE_SEC);
  }

  private static boolean failsQualityOrFieldGates(PoseObservation obs, FieldFrame frame) {
    Pose3d pose3d = obs.robotPose();
    return obs.tagCount() <= 0
        || obs.ambiguity() < 0.0
        || (obs.tagCount() == 1 && obs.ambiguity() > MAX_AMBIGUITY)
        || Math.abs(pose3d.getZ()) > MAX_Z_ERROR_METERS
        || !frame.isInsideField(pose3d.getX(), pose3d.getY(), FIELD_MARGIN_METERS);
  }

  private static boolean passesObservationGates(
      PoseObservation obs, double nowSec, boolean motionGateTripped, FieldFrame frame) {
    if (!isFinitePoseObservation(obs)) {
      return false;
    }
    if (motionGateTripped || isStaleOrFuture(obs.timestampSec(), nowSec)) {
      return false;
    }
    return !failsQualityOrFieldGates(obs, frame);
  }

  public static boolean isFinitePoseObservation(PoseObservation obs) {
    if (obs == null || obs.robotPose() == null) {
      return false;
    }
    Pose3d pose = obs.robotPose();
    Rotation3d rot = pose.getRotation();
    return Double.isFinite(obs.timestampSec())
        && Double.isFinite(obs.ambiguity())
        && Double.isFinite(obs.avgTagDistMeters())
        && obs.avgTagDistMeters() >= 0.0
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getZ())
        && Double.isFinite(rot.getX())
        && Double.isFinite(rot.getY())
        && Double.isFinite(rot.getZ());
  }

  /**
   * Computes the 6328-2026 linear odometry trust scalar across robot tilt ({@code 1.0} up to {@code
   * 5 deg}, ramping down to {@code 0.0} at {@code >= 25 deg}).
   */
  public static double computeOdometryTiltTrustScale(double maxTiltRad) {
    if (!Double.isFinite(maxTiltRad)) {
      return 0.0;
    }
    double absTilt = Math.abs(maxTiltRad);
    if (absTilt <= MAX_VISION_TILT_RAD) {
      return 1.0;
    }
    if (absTilt >= MAX_ODOMETRY_TILT_RAD) {
      return 0.0;
    }
    return 1.0 - (absTilt - MAX_VISION_TILT_RAD) / (MAX_ODOMETRY_TILT_RAD - MAX_VISION_TILT_RAD);
  }

  private void auditInterCameraConsensus(Pose2d[] latestCameraPose) {
    boolean allCamerasQuarantined = latestCameraPose.length >= 2;
    for (int k = 0; k < latestCameraPose.length; k++) {
      scratchWasQuarantined[k] = faultSupervisor.isCameraQuarantined(k);
      if (!scratchWasQuarantined[k]) {
        allCamerasQuarantined = false;
      }
    }
    for (int i = 0; i < latestCameraPose.length; i++) {
      if (latestCameraPose[i] == null || !Double.isFinite(latestCameraPoseTimestampSec[i])) {
        continue;
      }
      int peers = 0;
      for (int j = 0; j < latestCameraPose.length; j++) {
        boolean peerEligible = allCamerasQuarantined || !scratchWasQuarantined[j];
        if (i != j
            && latestCameraPose[j] != null
            && peerEligible
            && Double.isFinite(latestCameraPoseTimestampSec[j])
            && Math.abs(latestCameraPoseTimestampSec[i] - latestCameraPoseTimestampSec[j])
                <= MAX_CONSENSUS_PAIR_DT_SEC) {
          scratchPeerDistances[peers++] =
              latestCameraPose[i]
                  .getTranslation()
                  .getDistance(latestCameraPose[j].getTranslation());
        }
      }
      if (peers == 0) {
        continue;
      }
      Arrays.sort(scratchPeerDistances, 0, peers);
      double medianDist = scratchPeerDistances[(peers - 1) / 2];
      if (!scratchWasQuarantined[i] && peers < 2) {
        if (medianDist > FaultSupervisor.CAMERA_OUTLIER_THRESHOLD_METERS) {
          twoCameraTieActive = true;
          continue;
        }
      }
      faultSupervisor.auditCameraDiscrepancy(i, medianDist);
    }
  }

  /** Returns the latest raw 6-DOF tag observations logged by camera {@code cameraIndex}. */
  public RawTagObservation[] getLatestRawTagObservations(int cameraIndex) {
    if (cameraIndex < 0 || cameraIndex >= inputs.length) {
      return EMPTY_RAW_TAGS;
    }
    return inputs[cameraIndex].tagObservations;
  }

  public int getTotalFramesDrained() {
    return totalFramesDrained;
  }

  public int getAcceptedObservationCount() {
    return acceptedObservations;
  }

  public int getRejectedObservationCount() {
    return rejectedObservations;
  }

  public int getRejectedByMotionGateCount() {
    return rejectedByMotionGate;
  }

  public double getLastTagSightTimestampSec() {
    return lastTagSightTimestampSec;
  }

  /**
   * Feeds current gyro yaw, yaw rate, and seeded state to all camera IOs for MT1 -> MT2 handoff.
   */
  public void setRobotOrientation(Rotation2d yaw, double yawRateRadPerSec, boolean gyroSeeded) {
    setRobotOrientation(yaw, yawRateRadPerSec, gyroSeeded, 0.0);
  }

  /** Feeds current gyro yaw, yaw rate, seeded state, and tilt angle for motion-gate filtering. */
  public void setRobotOrientation(
      Rotation2d yaw, double yawRateRadPerSec, boolean gyroSeeded, double maxTiltRad) {
    recordMotionSample(yawRateRadPerSec, maxTiltRad, currentTimestampSec());
    for (VisionIO io : ios) {
      io.setRobotOrientation(yaw, yawRateRadPerSec, gyroSeeded);
    }
  }

  /** Records a motion sample at an explicit timestamp for deterministic yaw-rate lookback tests. */
  public void recordMotionSample(double yawRateRadPerSec, double maxTiltRad, double timestampSec) {
    if (Double.isFinite(maxTiltRad)) {
      latestTiltRad = Math.abs(maxTiltRad);
    }
    if (Double.isFinite(yawRateRadPerSec) && Double.isFinite(timestampSec)) {
      yawSampleTimestamps[yawSampleWriteIdx] = timestampSec;
      yawSampleAbsRates[yawSampleWriteIdx] = Math.abs(yawRateRadPerSec);
      yawSampleWriteIdx = (yawSampleWriteIdx + 1) % YAW_HISTORY_CAPACITY;
      if (yawSampleCount < YAW_HISTORY_CAPACITY) {
        yawSampleCount++;
      }
    }
  }

  public double getRecentPeakYawRateRadPerSec(double nowSec) {
    double maxRate = 0.0;
    for (int i = 0; i < yawSampleCount; i++) {
      double age = nowSec - yawSampleTimestamps[i];
      if (age >= -0.01 && age <= YAW_RATE_LOOKBACK_SEC) {
        maxRate = Math.max(maxRate, yawSampleAbsRates[i]);
      }
    }
    return maxRate;
  }

  public Optional<Pose2d> getLatestAcceptedPose() {
    return Optional.ofNullable(latestAcceptedPose);
  }

  /**
   * Returns the latest accepted pose whose yaw is trusted (multi-tag / MegaTag1, never single-tag
   * PhotonVision or MegaTag2 where angular std-dev is +Infinity).
   */
  public Optional<Pose2d> getLatestYawTrustedPose() {
    return Optional.ofNullable(latestYawTrustedPose);
  }

  /** Capture time paired with the yaw-trusted pose, not a newer translation-only observation. */
  public double getLatestYawTrustedTimestampSec() {
    return latestYawTrustedPose == null ? Double.NaN : latestYawTrustedTimestampSec;
  }

  public double getLastPeriodicTimestampSec() {
    return lastPeriodicTimestampSec;
  }

  public int getYawTrustedObservationCount() {
    return yawTrustedObservationCount;
  }

  public VisionIO getCameraIo(int index) {
    return ios[index];
  }

  public int getCameraCount() {
    return ios.length;
  }
}
