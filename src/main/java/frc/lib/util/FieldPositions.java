package frc.lib.util;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.Logger;

/**
 * Abstracts WPILib 2026 Wall/Blue vs. WPILib 2027 Center/Red coordinate origins, Full-Field /
 * Half-Field / Shop Micro-Arena bounds, and custom {@code apriltags.csv} {@link
 * AprilTagFieldLayout} loading backed by an immutable {@link FieldFrame}.
 */
public final class FieldPositions {
  public static final double FIELD_LENGTH_METERS = 16.541;

  /** 2026 REBUILT Welded & PathPlanner FlippingUtil exact field width (8.069 m). */
  public static final double FIELD_WIDTH_METERS = 8.069;

  public static final double HALF_FIELD_LENGTH_METERS = FIELD_LENGTH_METERS * 0.5;
  public static final double HALF_FIELD_WIDTH_METERS = FIELD_WIDTH_METERS * 0.5;
  public static final double SHOP_LENGTH_METERS = 5.000;
  public static final double SHOP_WIDTH_METERS = 3.000;

  public enum CoordinateSystem {
    WALL_BLUE_2026,
    CENTER_RED_2027
  }

  public enum FieldProfile {
    FULL_FIELD,
    HALF_FIELD_BLUE,
    HALF_FIELD_RED,
    SHOP_5X3
  }

  private static final AtomicReference<FieldFrame> ACTIVE_FRAME =
      new AtomicReference<>(FieldFrame.DEFAULT);
  private static final AtomicReference<Boolean> RED_ALLIANCE_OVERRIDE = new AtomicReference<>(null);

  private FieldPositions() {}

  /** Returns the current immutable {@link FieldFrame}. */
  public static FieldFrame getActiveFrame() {
    return ACTIVE_FRAME.get();
  }

  /** Replaces the active {@link FieldFrame} atomically and records its coordinate/profile state. */
  public static void setActiveFrame(FieldFrame frame) {
    FieldFrame resolved = (frame != null) ? frame : FieldFrame.DEFAULT;
    ACTIVE_FRAME.set(resolved);
    Logger.recordOutput("Field/CoordinateSystem", resolved.coordinateSystem().name());
    Logger.recordOutput("Field/Profile", resolved.fieldProfile().name());
  }

  public static CoordinateSystem getCoordinateSystem() {
    return ACTIVE_FRAME.get().coordinateSystem();
  }

  public static void setCoordinateSystem(CoordinateSystem system) {
    CoordinateSystem resolved = (system != null) ? system : CoordinateSystem.WALL_BLUE_2026;
    ACTIVE_FRAME.updateAndGet(frame -> frame.withCoordinateSystem(resolved));
    Logger.recordOutput("Field/CoordinateSystem", resolved.name());
  }

  /**
   * Returns the active field profile. Automatically locks to {@link FieldProfile#FULL_FIELD} when
   * connected to FMS at competition.
   */
  public static FieldProfile getFieldProfile() {
    return ACTIVE_FRAME.get().effectiveFieldProfile();
  }

  /**
   * Sets symmetric shop/arena dimensions centered on {@code (0, 0)} (e.g., from {@code
   * parameters.csv}).
   */
  public static void setShopDimensions(double lengthMeters, double widthMeters) {
    if (!Double.isFinite(lengthMeters)
        || !Double.isFinite(widthMeters)
        || lengthMeters <= 1.0
        || widthMeters <= 1.0) {
      throw new IllegalArgumentException(
          "Shop dimensions must be finite and > 1.0m (got "
              + lengthMeters
              + "m x "
              + widthMeters
              + "m)");
    }
    ACTIVE_FRAME.updateAndGet(frame -> frame.withShopDimensions(lengthMeters, widthMeters));
  }

  /**
   * Sets asymmetric auto-measured arena wall bounds {@code [minX, maxX] x [minY, maxY]} in meters.
   */
  public static void setCustomArenaBounds(double minX, double maxX, double minY, double maxY) {
    if (!Double.isFinite(minX)
        || !Double.isFinite(maxX)
        || !Double.isFinite(minY)
        || !Double.isFinite(maxY)
        || maxX <= minX
        || maxY <= minY) {
      throw new IllegalArgumentException(
          String.format(
              "Invalid arena bounds: X=[%.2f, %.2f], Y=[%.2f, %.2f]", minX, maxX, minY, maxY));
    }
    ACTIVE_FRAME.updateAndGet(frame -> frame.withCustomArenaBounds(minX, maxX, minY, maxY));
  }

  /** Resets shop/arena bounds to the default 5.0m x 3.0m ({@code [-2.5, +2.5] x [-1.5, +1.5]}). */
  public static void resetShopDimensions() {
    ACTIVE_FRAME.updateAndGet(
        frame -> frame.withShopDimensions(SHOP_LENGTH_METERS, SHOP_WIDTH_METERS));
  }

  public static double getShopMinX() {
    return ACTIVE_FRAME.get().shopMinX();
  }

  public static double getShopMaxX() {
    return ACTIVE_FRAME.get().shopMaxX();
  }

  public static double getShopMinY() {
    return ACTIVE_FRAME.get().shopMinY();
  }

  public static double getShopMaxY() {
    return ACTIVE_FRAME.get().shopMaxY();
  }

  public static double getShopLengthMeters() {
    return ACTIVE_FRAME.get().shopLengthMeters();
  }

  public static double getShopWidthMeters() {
    return ACTIVE_FRAME.get().shopWidthMeters();
  }

  public static void setFieldProfile(FieldProfile profile) {
    FieldProfile resolved = (profile != null) ? profile : FieldProfile.FULL_FIELD;
    ACTIVE_FRAME.updateAndGet(frame -> frame.withFieldProfile(resolved));
    Logger.recordOutput("Field/Profile", resolved.name());
  }

  public static void setAllianceOverride(Boolean isRed) {
    RED_ALLIANCE_OVERRIDE.set(isRed);
  }

  static Boolean getAllianceOverrideInternal() {
    return RED_ALLIANCE_OVERRIDE.get();
  }

  /** Converts a Pose2d from 2026 Wall/Blue origin to 2027 Center/Red origin. */
  public static Pose2d wallBlueToCenterRed(Pose2d wallBlue) {
    return ACTIVE_FRAME.get().wallBlueToCenterRed(wallBlue);
  }

  /** Converts a Pose2d from 2027 Center/Red origin back to 2026 Wall/Blue origin. */
  public static Pose2d centerRedToWallBlue(Pose2d centerRed) {
    return ACTIVE_FRAME.get().centerRedToWallBlue(centerRed);
  }

  /**
   * Converts a canonical 2026 Wall/Blue pose into the currently active {@link CoordinateSystem}.
   */
  public static Pose2d fromWallBlue(Pose2d wallBluePose) {
    return ACTIVE_FRAME.get().fromWallBlue(wallBluePose);
  }

  /** Converts a canonical 2026 Wall/Blue translation into the active {@link CoordinateSystem}. */
  public static Translation2d fromWallBlue(Translation2d wallBlueTranslation) {
    return ACTIVE_FRAME.get().fromWallBlue(wallBlueTranslation);
  }

  /** Converts a pose from the active {@link CoordinateSystem} back to 2026 Wall/Blue. */
  public static Pose2d toWallBlue(Pose2d activePose) {
    return ACTIVE_FRAME.get().toWallBlue(activePose);
  }

  public static boolean isInsideField(double x, double y, double marginMeters) {
    return ACTIVE_FRAME.get().isInsideField(x, y, marginMeters);
  }

  public static boolean isInsideField(
      double x, double y, double marginMeters, CoordinateSystem sys, FieldProfile profile) {
    return ACTIVE_FRAME
        .get()
        .withCoordinateSystem(sys)
        .withFieldProfile(profile)
        .isInsideField(x, y, marginMeters);
  }

  public static boolean isRedAlliance() {
    return ACTIVE_FRAME.get().isRedAlliance();
  }

  /**
   * Mirrors a pose across midfield using 2026 REBUILT 180-degree rotational symmetry {@code (L - x,
   * W - y, theta + pi)} in the active {@link CoordinateSystem}.
   */
  public static Pose2d mirror(Pose2d pose) {
    return ACTIVE_FRAME.get().mirrorRotational(pose);
  }

  /** Mirrors a pose rotationally (both X and Y) around field center in the active frame. */
  public static Pose2d mirrorRotational(Pose2d pose) {
    return ACTIVE_FRAME.get().mirrorRotational(pose);
  }

  /**
   * Explicitly reflects a pose across midfield in X only: {@code (L - x, y, pi - theta)} in {@code
   * WALL_BLUE_2026} or {@code (-x, y, pi - theta)} in {@code CENTER_RED_2027}.
   */
  public static Pose2d mirrorReflection(Pose2d pose) {
    return ACTIVE_FRAME.get().mirrorReflection(pose);
  }

  /** Resolves a canonical Blue-alliance pose (in Wall/Blue) for the active alliance and frame. */
  public static Pose2d forAlliance(Pose2d blueWallPose) {
    return ACTIVE_FRAME.get().forAlliance(blueWallPose);
  }

  /** Resolves a canonical Blue-alliance translation (in Wall/Blue) for the active alliance. */
  public static Translation2d forAlliance(Translation2d blueWallTranslation) {
    return ACTIVE_FRAME.get().forAlliance(blueWallTranslation);
  }

  /** Returns the operator forward heading for the current alliance in the active frame. */
  public static Rotation2d operatorForward() {
    return ACTIVE_FRAME.get().operatorForward();
  }

  /** Configures an {@link AprilTagFieldLayout} origin to match the active coordinate system. */
  public static AprilTagFieldLayout configureLayoutOrigin(AprilTagFieldLayout layout) {
    return ACTIVE_FRAME.get().configureLayoutOrigin(layout);
  }

  /**
   * Loads the active {@link AprilTagFieldLayout} from {@code apriltags.csv} in {@link FluxFig} when
   * present (using {@code fieldLengthMeters}/{@code fieldWidthMeters} from {@code parameters.csv}),
   * falling back cleanly to {@link AprilTagFields#k2026RebuiltWelded} when absent.
   */
  public static AprilTagFieldLayout loadAprilTagLayout(FluxFig fig) {
    return loadAprilTagLayout(fig, ACTIVE_FRAME.get());
  }

  /**
   * Loads the active {@link AprilTagFieldLayout} from {@code apriltags.csv} in {@link FluxFig} when
   * present and aligns its origin to {@code frame}, falling back to {@link
   * AprilTagFields#k2026RebuiltWelded} when {@code apriltags.csv} is absent or empty.
   */
  public static AprilTagFieldLayout loadAprilTagLayout(FluxFig fig, FieldFrame frame) {
    FieldFrame activeFrame = (frame != null) ? frame : ACTIVE_FRAME.get();
    if (fig != null) {
      List<AprilTagSpec> customSpecs = fig.getAprilTags();
      if (customSpecs != null && !customSpecs.isEmpty()) {
        List<AprilTag> tags = new ArrayList<>(customSpecs.size());
        for (AprilTagSpec spec : customSpecs) {
          Pose3d pose =
              new Pose3d(
                  spec.xMeters(),
                  spec.yMeters(),
                  spec.zMeters(),
                  new Rotation3d(
                      Units.degreesToRadians(spec.rollDeg()),
                      Units.degreesToRadians(spec.pitchDeg()),
                      Units.degreesToRadians(spec.yawDeg())));
          tags.add(new AprilTag(spec.id(), pose));
        }
        double defaultLen =
            (activeFrame.effectiveFieldProfile() == FieldProfile.SHOP_5X3)
                ? activeFrame.shopLengthMeters()
                : activeFrame.fieldLengthMeters();
        double defaultWid =
            (activeFrame.effectiveFieldProfile() == FieldProfile.SHOP_5X3)
                ? activeFrame.shopWidthMeters()
                : activeFrame.fieldWidthMeters();
        double fieldLen = readPositiveFiniteParameter(fig, "fieldLengthMeters", defaultLen);
        double fieldWid = readPositiveFiniteParameter(fig, "fieldWidthMeters", defaultWid);
        AprilTagFieldLayout customLayout = new AprilTagFieldLayout(tags, fieldLen, fieldWid);
        return activeFrame
            .withFieldDimensions(fieldLen, fieldWid)
            .configureLayoutOrigin(customLayout);
      }
    }
    return activeFrame.configureLayoutOrigin(
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded));
  }

  private static double readPositiveFiniteParameter(FluxFig fig, String key, double fallback) {
    if (!fig.hasParameter(key)) {
      return fallback;
    }
    try {
      double val = fig.getDouble(key);
      if (Double.isFinite(val) && val > 1.0) {
        return val;
      }
    } catch (RuntimeException e) {
      DriverStation.reportWarning(
          "FieldPositions: invalid parameter '" + key + "': " + e.getMessage(), false);
    }
    return fallback;
  }
}
