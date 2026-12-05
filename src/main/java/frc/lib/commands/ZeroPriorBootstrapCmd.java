package frc.lib.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.drive.Drive;
import frc.lib.util.FieldPositions;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIO.RawTagObservation;
import frc.lib.vision.ZeroPriorBootstrapSolver;
import frc.lib.vision.ZeroPriorBootstrapSolver.PivotObservationPair;
import frc.lib.vision.ZeroPriorBootstrapSolver.SolvedCameraExtrinsics;
import frc.lib.vision.ZeroPriorBootstrapSolver.TranslationObservationPair;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Guided Zero-Tape-Measure Camera &amp; Room Calibration Command ({@code ZeroPriorBootstrapCmd}).
 *
 * <p>Executes the 4-phase {@link ZeroPriorBootstrapSolver} maneuver ({@code AX = XB} L-shaped
 * translation, in-place pivot wiggle, and 360-deg room sweep) inside the {@code 1.0m x 1.0m} center
 * square while collecting real {@link RawTagObservation}s from {@link Vision}. Cuts motor outputs
 * cleanly via {@link Drive#stopOutputs()} on Dead-Man release, and never fabricates synthetic
 * camera extrinsics when live tag pairs are absent (directing operators to the offline {@code
 * FluxProcessor} calibration solver instead).
 */
public class ZeroPriorBootstrapCmd extends Command {
  public static final double SKIP_RESIDUAL_THRESHOLD_METERS = 0.030;
  public static final int TOTAL_CALIBRATION_LOOPS = 32;
  public static final Path CALIBRATED_CAMERAS_CSV_PATH = Path.of("/tmp/cameras-calibrated.csv");
  public static final Path SHOP_ARENA_JSON_PATH = Path.of("/tmp/shop-5x3.json");

  private final Drive drive;
  private final Vision vision;
  private final BooleanSupplier deadManHeldSupplier;
  private final Path calibratedCamerasCsvPath;
  private final Path shopArenaJsonPath;
  private final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();
  private double currentCameraResidualMeters = 99.0;

  private final List<Translation2d> observedWallTags = new ArrayList<>();
  private final List<TranslationObservationPair> recordedTranslationPairs = new ArrayList<>();
  private final List<PivotObservationPair> recordedPivotPairs = new ArrayList<>();

  private int loopCount = 0;
  private boolean skipped = false;
  private boolean completed = false;
  private int trackedTagId = -1;
  private Pose2d prevSamplePose = null;
  private Translation2d prevTagInCam = null;
  private double lastObservedCameraZ = 0.51;
  private SolvedCameraExtrinsics solvedExtrinsics = null;

  public ZeroPriorBootstrapCmd(Drive drive, BooleanSupplier deadManHeldSupplier) {
    this(drive, null, deadManHeldSupplier);
  }

  public ZeroPriorBootstrapCmd(Drive drive, Vision vision, BooleanSupplier deadManHeldSupplier) {
    this(drive, vision, deadManHeldSupplier, CALIBRATED_CAMERAS_CSV_PATH, SHOP_ARENA_JSON_PATH);
  }

  public ZeroPriorBootstrapCmd(
      Drive drive,
      Vision vision,
      BooleanSupplier deadManHeldSupplier,
      Path calibratedCamerasCsvPath,
      Path shopArenaJsonPath) {
    this.drive = drive;
    this.vision = vision;
    this.deadManHeldSupplier = (deadManHeldSupplier != null) ? deadManHeldSupplier : () -> false;
    this.calibratedCamerasCsvPath =
        (calibratedCamerasCsvPath != null) ? calibratedCamerasCsvPath : CALIBRATED_CAMERAS_CSV_PATH;
    this.shopArenaJsonPath = (shopArenaJsonPath != null) ? shopArenaJsonPath : SHOP_ARENA_JSON_PATH;
    addRequirements(drive);
  }

  /** Sets the measured inter-camera residual so calibrated cameras skip the bootstrap routine. */
  public void setCurrentCameraResidualMeters(double residualMeters) {
    currentCameraResidualMeters = residualMeters;
  }

  /** Adds an observed wall AprilTag position in room coordinates for auto-measuring room bounds. */
  public void addObservedWallTag(Translation2d tagFieldMeters) {
    if (tagFieldMeters != null) {
      observedWallTags.add(tagFieldMeters);
    }
  }

  @Override
  public void initialize() {
    loopCount = 0;
    completed = false;
    solvedExtrinsics = null;
    trackedTagId = -1;
    prevSamplePose = null;
    prevTagInCam = null;
    recordedTranslationPairs.clear();
    recordedPivotPairs.clear();
    skipped = currentCameraResidualMeters < SKIP_RESIDUAL_THRESHOLD_METERS;
    Logger.recordOutput("ZeroPriorBootstrap/Skipped", skipped);
    Logger.recordOutput("ZeroPriorBootstrap/Completed", false);
    Logger.recordOutput("ZeroPriorBootstrap/Status", skipped ? "SKIPPED" : "RUNNING");
  }

  @Override
  public void execute() {
    if (skipped) {
      completed = true;
      return;
    }
    if (!deadManHeldSupplier.getAsBoolean()) {
      drive.stopOutputs();
      return;
    }

    loopCount++;
    if (loopCount <= 8) {
      scratchFieldSpeeds.vxMetersPerSecond = 0.6;
      scratchFieldSpeeds.vyMetersPerSecond = 0.0;
      scratchFieldSpeeds.omegaRadiansPerSecond = 0.0;
      drive.runFieldRelative(scratchFieldSpeeds, true, drive.getLastVisionSightAgeSec());
      recordLiveObservation(false);
      Logger.recordOutput("ZeroPriorBootstrap/Phase", "PHASE_1_L_TRANSLATION");
    } else if (loopCount <= 16) {
      scratchFieldSpeeds.vxMetersPerSecond = 0.0;
      scratchFieldSpeeds.vyMetersPerSecond = 0.6;
      scratchFieldSpeeds.omegaRadiansPerSecond = 0.0;
      drive.runFieldRelative(scratchFieldSpeeds, true, drive.getLastVisionSightAgeSec());
      recordLiveObservation(false);
      Logger.recordOutput("ZeroPriorBootstrap/Phase", "PHASE_1_L_TRANSLATION");
    } else if (loopCount <= 24) {
      if (loopCount == 17) {
        prevSamplePose = null;
        prevTagInCam = null;
      }
      scratchFieldSpeeds.vxMetersPerSecond = 0.0;
      scratchFieldSpeeds.vyMetersPerSecond = 0.0;
      scratchFieldSpeeds.omegaRadiansPerSecond = 1.8;
      drive.runFieldRelative(scratchFieldSpeeds, true, drive.getLastVisionSightAgeSec());
      recordLiveObservation(true);
      Logger.recordOutput("ZeroPriorBootstrap/Phase", "PHASE_2_PIVOT_WIGGLE");
    } else {
      scratchFieldSpeeds.vxMetersPerSecond = 0.0;
      scratchFieldSpeeds.vyMetersPerSecond = 0.0;
      scratchFieldSpeeds.omegaRadiansPerSecond = 3.0;
      drive.runFieldRelative(scratchFieldSpeeds, true, drive.getLastVisionSightAgeSec());
      Logger.recordOutput("ZeroPriorBootstrap/Phase", "PHASE_4_ROOM_SWEEP");
    }

    if (loopCount >= TOTAL_CALIBRATION_LOOPS) {
      solvedExtrinsics = solveMeasuredExtrinsicsAndPersist();
      completed = true;
    }
  }

  private void recordLiveObservation(boolean pivotPhase) {
    if (vision == null || vision.getCameraCount() <= 0) {
      return;
    }
    RawTagObservation[] rawTags = vision.getLatestRawTagObservations(0);
    if (rawTags.length == 0) {
      return;
    }
    RawTagObservation chosen = null;
    if (trackedTagId >= 0) {
      for (RawTagObservation obs : rawTags) {
        if (obs.tagId() == trackedTagId) {
          chosen = obs;
          break;
        }
      }
    }
    if (chosen == null) {
      chosen = rawTags[0];
      trackedTagId = chosen.tagId();
      prevSamplePose = null;
      prevTagInCam = null;
    }
    Transform3d c2t = chosen.cameraToTarget();
    Translation2d tagInCam;
    if (c2t != null && c2t.getTranslation().getNorm() > 1e-4) {
      tagInCam = new Translation2d(c2t.getX(), c2t.getY());
      if (Double.isFinite(c2t.getZ()) && Math.abs(c2t.getZ()) > 1e-4) {
        lastObservedCameraZ = Math.abs(c2t.getZ());
      }
    } else if (Double.isFinite(chosen.distanceMeters()) && chosen.distanceMeters() > 1e-4) {
      tagInCam =
          new Translation2d(
              chosen.distanceMeters() * Math.cos(chosen.txRad()),
              chosen.distanceMeters() * Math.sin(chosen.txRad()));
    } else {
      return;
    }

    Pose2d currentPose = drive.getPose();
    if (prevSamplePose != null && prevTagInCam != null) {
      if (pivotPhase) {
        Rotation2d dTheta = currentPose.getRotation().minus(prevSamplePose.getRotation());
        if (Math.abs(dTheta.getRadians()) > Math.toRadians(3.0)) {
          recordedPivotPairs.add(new PivotObservationPair(dTheta, prevTagInCam, tagInCam));
          prevSamplePose = currentPose;
          prevTagInCam = tagInCam;
        }
      } else {
        Translation2d dRobot = currentPose.getTranslation().minus(prevSamplePose.getTranslation());
        Translation2d dTag = tagInCam.minus(prevTagInCam);
        if (dRobot.getNorm() > 0.04 && dTag.getNorm() > 0.02) {
          recordedTranslationPairs.add(new TranslationObservationPair(dRobot, dTag));
          prevSamplePose = currentPose;
          prevTagInCam = tagInCam;
        }
      }
    } else {
      prevSamplePose = currentPose;
      prevTagInCam = tagInCam;
    }
  }

  private SolvedCameraExtrinsics solveMeasuredExtrinsicsAndPersist() {
    persistRoomBoundsIfMeasured();
    if (recordedTranslationPairs.size() < 2 || recordedPivotPairs.isEmpty()) {
      Logger.recordOutput("ZeroPriorBootstrap/Status", "NO_VISION_OBSERVATIONS_USE_OFFLINE_SOLVER");
      DriverStation.reportWarning(
          "ZeroPriorBootstrapCmd: insufficient live VisionIO tag pairs (trans="
              + recordedTranslationPairs.size()
              + ", pivot="
              + recordedPivotPairs.size()
              + "); skipping synthetic camera calibration — run offline FluxProcessor solver on"
              + " recorded .wpilog.",
          false);
      return null;
    }

    SolvedCameraExtrinsics solved =
        ZeroPriorBootstrapSolver.solveExtrinsics(
            recordedTranslationPairs, recordedPivotPairs, lastObservedCameraZ);
    persistCalibratedCameraCsv(solved);
    Logger.recordOutput("ZeroPriorBootstrap/Status", "SOLVED_FROM_LIVE_VISION");
    return solved;
  }

  private void persistRoomBoundsIfMeasured() {
    if (observedWallTags.isEmpty()) {
      return;
    }
    double minX = observedWallTags.stream().mapToDouble(Translation2d::getX).min().orElse(-2.50);
    double maxX = observedWallTags.stream().mapToDouble(Translation2d::getX).max().orElse(2.50);
    double minY = observedWallTags.stream().mapToDouble(Translation2d::getY).min().orElse(-1.50);
    double maxY = observedWallTags.stream().mapToDouble(Translation2d::getY).max().orElse(1.50);

    if (maxX - minX >= 2.0 && maxY - minY >= 2.0) {
      FieldPositions.setCustomArenaBounds(minX, maxX, minY, maxY);
      try {
        String shopJson =
            String.format(
                Locale.US,
                "{\n"
                    + "  \"fieldProfile\": \"SHOP_5X3\",\n"
                    + "  \"minXMeters\": %.3f,\n"
                    + "  \"maxXMeters\": %.3f,\n"
                    + "  \"minYMeters\": %.3f,\n"
                    + "  \"maxYMeters\": %.3f,\n"
                    + "  \"lengthMeters\": %.3f,\n"
                    + "  \"widthMeters\": %.3f\n"
                    + "}\n",
                minX,
                maxX,
                minY,
                maxY,
                maxX - minX,
                maxY - minY);
        if (shopArenaJsonPath.getParent() != null) {
          Files.createDirectories(shopArenaJsonPath.getParent());
        }
        Files.writeString(shopArenaJsonPath, shopJson, StandardCharsets.UTF_8);
      } catch (IOException e) {
        DriverStation.reportWarning(
            "ZeroPriorBootstrapCmd: failed to write " + shopArenaJsonPath + ": " + e.getMessage(),
            false);
      }
    }
  }

  private void persistCalibratedCameraCsv(SolvedCameraExtrinsics solved) {
    try {
      String csv =
          String.format(
              Locale.US,
              "cameraName,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg%n"
                  + "camera0,%.4f,%.4f,%.4f,0.0,0.0,%.2f%n",
              solved.xMeters(),
              solved.yMeters(),
              solved.zMeters(),
              Math.toDegrees(solved.yawRad()));
      if (calibratedCamerasCsvPath.getParent() != null) {
        Files.createDirectories(calibratedCamerasCsvPath.getParent());
      }
      Files.writeString(calibratedCamerasCsvPath, csv, StandardCharsets.UTF_8);
    } catch (IOException e) {
      DriverStation.reportWarning(
          "ZeroPriorBootstrapCmd: failed to write "
              + calibratedCamerasCsvPath
              + ": "
              + e.getMessage(),
          false);
    }
  }

  @Override
  public boolean isFinished() {
    return completed;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stopOutputs();
    Logger.recordOutput("ZeroPriorBootstrap/Completed", completed && !interrupted);
  }

  public boolean wasSkipped() {
    return skipped;
  }

  public boolean isCompleted() {
    return completed;
  }

  public SolvedCameraExtrinsics getSolvedExtrinsics() {
    return solvedExtrinsics;
  }
}
