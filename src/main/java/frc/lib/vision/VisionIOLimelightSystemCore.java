package frc.lib.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Deque;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Native SystemCore USB 3.0 Limelight OS ({@code limelightsc0}..{@code limelightsc3} on physical
 * ports {@code USB 0..3}) adapter for {@link VisionIO}.
 *
 * <p>Uses unconstrained 3D PnP ({@code MegaTag1}) while disabled/unseeded, switches to
 * gyro-constrained {@code MegaTag2} once gyro heading is seeded (converting active-frame yaw into
 * WPILib Blue coordinates for {@code robot_orientation_set}), drains the full NT4 pose queue every
 * cycle, and clears {@code inputs.connected} whenever no valid packet arrives within {@link
 * #PACKET_TIMEOUT_SEC}.
 */
public class VisionIOLimelightSystemCore implements VisionIO {
  public static final double PACKET_TIMEOUT_SEC = 0.50;

  private static final PoseObservation[] EMPTY_POSE_OBS = new PoseObservation[0];
  private static final RawTagObservation[] EMPTY_TAG_OBS = new RawTagObservation[0];
  private static final int[] EMPTY_TAG_IDS = new int[0];

  private final CameraSpec config;
  private final Supplier<FieldFrame> fieldFrameSupplier;
  private final DoubleSupplier clockSecSupplier;
  private final DoubleArrayPublisher orientationPub;
  private final DoubleArraySubscriber mt1Sub;
  private final DoubleArraySubscriber mt2Sub;
  private final Deque<PoseObservation> injectedQueue = new ArrayDeque<>();
  private final double[] orientationBuffer = new double[6];
  private final List<PoseObservation> observationsBuffer = new ArrayList<>();
  private final Set<Integer> tagIdsBuffer = new HashSet<>();

  private boolean gyroSeeded = false;
  private double lastPacketTimestampSec = Double.NEGATIVE_INFINITY;

  public VisionIOLimelightSystemCore(CameraSpec config) {
    this(config, FieldPositions::getActiveFrame, Timer::getFPGATimestamp);
  }

  public VisionIOLimelightSystemCore(
      CameraSpec config, Supplier<FieldFrame> fieldFrameSupplier, DoubleSupplier clockSecSupplier) {
    if (config == null) {
      throw new IllegalArgumentException("CameraSpec must not be null");
    }
    if (config.portIndex() < 0 || config.portIndex() > 3) {
      throw new IllegalArgumentException(
          "SystemCore direct USB cameras must use root ports USB 0..3 (got portIndex="
              + config.portIndex()
              + " on "
              + config.cameraName()
              + "). Never use a USB hub.");
    }
    this.config = config;
    this.fieldFrameSupplier =
        (fieldFrameSupplier != null) ? fieldFrameSupplier : FieldPositions::getActiveFrame;
    this.clockSecSupplier = (clockSecSupplier != null) ? clockSecSupplier : Timer::getFPGATimestamp;

    String tableName =
        config.cameraName().startsWith("limelight")
            ? config.cameraName()
            : "limelightsc" + config.portIndex();
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    this.orientationPub = table.getDoubleArrayTopic("robot_orientation_set").publish();
    this.mt1Sub = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0]);
    this.mt2Sub = table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[0]);
  }

  public CameraSpec getConfig() {
    return config;
  }

  @Override
  public void setRobotOrientation(Rotation2d yaw, double yawRateRadPerSec, boolean gyroSeeded) {
    this.gyroSeeded = gyroSeeded;
    if (yaw == null || !Double.isFinite(yaw.getRadians())) {
      return;
    }
    // Limelight botpose_orb_wpiblue expects heading in canonical WPILib Wall/Blue coordinates.
    FieldFrame frame = fieldFrameSupplier.get();
    Rotation2d wallBlueYaw = frame.toWallBlue(new Pose2d(Translation2d.kZero, yaw)).getRotation();
    orientationBuffer[0] = wallBlueYaw.getDegrees();
    orientationBuffer[1] =
        Double.isFinite(yawRateRadPerSec) ? Units.radiansToDegrees(yawRateRadPerSec) : 0.0;
    orientationPub.set(orientationBuffer);
  }

  /** Injects synthetic queued observations for deterministic multi-frame queue draining tests. */
  public void injectObservationsForTest(PoseObservation... observations) {
    for (PoseObservation obs : observations) {
      if (obs != null) {
        injectedQueue.addLast(obs);
      }
    }
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    observationsBuffer.clear();
    tagIdsBuffer.clear();
    double nowSec = clockSecSupplier.getAsDouble();
    FieldFrame frame = fieldFrameSupplier.get();

    while (!injectedQueue.isEmpty()) {
      observationsBuffer.add(injectedQueue.removeFirst());
      lastPacketTimestampSec = nowSec;
    }

    DoubleArraySubscriber activeSub = gyroSeeded ? mt2Sub : mt1Sub;
    DoubleArraySubscriber inactiveSub = gyroSeeded ? mt1Sub : mt2Sub;
    inactiveSub.readQueue();
    ObservationType obsType = gyroSeeded ? ObservationType.MEGATAG_2 : ObservationType.MEGATAG_1;

    for (TimestampedDoubleArray sample : activeSub.readQueue()) {
      double[] raw = sample.value;
      if (raw.length < 11) {
        continue;
      }
      lastPacketTimestampSec = nowSec;
      int tagCount = (int) raw[7];
      if (tagCount <= 0) {
        continue;
      }
      double latencySec = raw[6] / 1000.0;
      double timestampSec = (sample.timestamp / 1.0e6) - latencySec;
      Pose2d activePose2d =
          frame.fromWallBlue(new Pose2d(raw[0], raw[1], Rotation2d.fromDegrees(raw[5])));
      Pose3d pose =
          new Pose3d(
              activePose2d.getX(),
              activePose2d.getY(),
              raw[2],
              new Rotation3d(
                  Units.degreesToRadians(raw[3]),
                  Units.degreesToRadians(raw[4]),
                  activePose2d.getRotation().getRadians()));
      double avgDist = raw[9];
      double ambiguity = (raw.length >= 18 && tagCount == 1) ? raw[17] : 0.0;
      observationsBuffer.add(
          new PoseObservation(timestampSec, pose, ambiguity, tagCount, avgDist, obsType));

      for (int i = 11; i + 6 < raw.length; i += 7) {
        tagIdsBuffer.add((int) raw[i]);
      }
    }

    double packetAgeSec = nowSec - lastPacketTimestampSec;
    inputs.connected =
        Double.isFinite(lastPacketTimestampSec)
            && Double.isFinite(packetAgeSec)
            && packetAgeSec >= -0.05
            && packetAgeSec <= PACKET_TIMEOUT_SEC;
    inputs.framesDrainedThisCycle = observationsBuffer.size();
    inputs.poseObservations =
        observationsBuffer.isEmpty()
            ? EMPTY_POSE_OBS
            : observationsBuffer.toArray(new PoseObservation[0]);
    inputs.tagObservations = EMPTY_TAG_OBS;
    if (tagIdsBuffer.isEmpty()) {
      inputs.tagIds = EMPTY_TAG_IDS;
    } else {
      int[] sortedTags = new int[tagIdsBuffer.size()];
      int idx = 0;
      for (int tagId : tagIdsBuffer) {
        sortedTags[idx++] = tagId;
      }
      Arrays.sort(sortedTags);
      inputs.tagIds = sortedTags;
    }
  }
}
