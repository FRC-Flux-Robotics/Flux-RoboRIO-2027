package frc.lib.util;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.lib.fluxfig.FluxFig;
import frc.lib.util.FieldPositions.CoordinateSystem;
import frc.lib.util.FieldPositions.FieldProfile;

/**
 * Immutable coordinate-frame and arena-bounds contract encapsulating the active {@link
 * CoordinateSystem}, {@link FieldProfile}, full-field dimensions, and bounded shop/carpet envelope
 * so {@code Drive}, {@code Vision}, {@code SafeAutoBuilder}, {@code VirtualGeofence}, and commands
 * can operate without mutating global static state.
 */
public record FieldFrame(
    CoordinateSystem coordinateSystem,
    FieldProfile fieldProfile,
    double fieldLengthMeters,
    double fieldWidthMeters,
    double shopMinX,
    double shopMaxX,
    double shopMinY,
    double shopMaxY) {

  /** Canonical 2026 REBUILT default frame ({@code WALL_BLUE_2026}, {@code FULL_FIELD}). */
  public static final FieldFrame DEFAULT =
      new FieldFrame(
          CoordinateSystem.WALL_BLUE_2026,
          FieldProfile.FULL_FIELD,
          FieldPositions.FIELD_LENGTH_METERS,
          FieldPositions.FIELD_WIDTH_METERS,
          -FieldPositions.SHOP_LENGTH_METERS * 0.5,
          FieldPositions.SHOP_LENGTH_METERS * 0.5,
          -FieldPositions.SHOP_WIDTH_METERS * 0.5,
          FieldPositions.SHOP_WIDTH_METERS * 0.5);

  public FieldFrame {
    coordinateSystem =
        (coordinateSystem != null) ? coordinateSystem : CoordinateSystem.WALL_BLUE_2026;
    fieldProfile = (fieldProfile != null) ? fieldProfile : FieldProfile.FULL_FIELD;
    if (!Double.isFinite(fieldLengthMeters)
        || !Double.isFinite(fieldWidthMeters)
        || fieldLengthMeters <= 1.0
        || fieldWidthMeters <= 1.0) {
      throw new IllegalArgumentException(
          "Field dimensions must be finite and > 1.0m (got "
              + fieldLengthMeters
              + "m x "
              + fieldWidthMeters
              + "m)");
    }
    if (!Double.isFinite(shopMinX)
        || !Double.isFinite(shopMaxX)
        || !Double.isFinite(shopMinY)
        || !Double.isFinite(shopMaxY)
        || shopMaxX <= shopMinX
        || shopMaxY <= shopMinY) {
      throw new IllegalArgumentException(
          "Invalid arena bounds: X=["
              + shopMinX
              + ", "
              + shopMaxX
              + "], Y=["
              + shopMinY
              + ", "
              + shopMaxY
              + "]");
    }
  }

  /**
   * Builds an immutable {@link FieldFrame} directly from {@link FluxFig} {@code parameters.csv}.
   */
  public static FieldFrame fromFluxFig(FluxFig fig) {
    if (fig == null) {
      return DEFAULT;
    }
    CoordinateSystem coordSys = CoordinateSystem.WALL_BLUE_2026;
    if (fig.hasParameter("coordinateSystem")) {
      String raw = fig.getString("coordinateSystem").trim();
      if ("CENTER_RED_2027".equalsIgnoreCase(raw)) {
        coordSys = CoordinateSystem.CENTER_RED_2027;
      }
    }

    FieldProfile profile = FieldProfile.FULL_FIELD;
    if (fig.hasParameter("fieldProfile")) {
      String rawProfile = fig.getString("fieldProfile").trim();
      try {
        profile = FieldProfile.valueOf(rawProfile);
      } catch (IllegalArgumentException e) {
        DriverStation.reportError(
            "Invalid FluxFig fieldProfile='"
                + rawProfile
                + "'; failing closed to SHOP_5X3 bounded geofence.",
            false);
        profile = FieldProfile.SHOP_5X3;
      }
    }

    double fieldLen = FieldPositions.FIELD_LENGTH_METERS;
    if (fig.hasParameter("fieldLengthMeters")) {
      double parsed = safeReadDouble(fig, "fieldLengthMeters", fieldLen);
      if (Double.isFinite(parsed) && parsed > 1.0) {
        fieldLen = parsed;
      }
    }
    double fieldWid = FieldPositions.FIELD_WIDTH_METERS;
    if (fig.hasParameter("fieldWidthMeters")) {
      double parsed = safeReadDouble(fig, "fieldWidthMeters", fieldWid);
      if (Double.isFinite(parsed) && parsed > 1.0) {
        fieldWid = parsed;
      }
    }

    double shopLen = FieldPositions.SHOP_LENGTH_METERS;
    double shopWid = FieldPositions.SHOP_WIDTH_METERS;
    if (fig.hasParameter("shopLengthMeters")) {
      shopLen = safeReadDouble(fig, "shopLengthMeters", shopLen);
    }
    if (fig.hasParameter("shopWidthMeters")) {
      shopWid = safeReadDouble(fig, "shopWidthMeters", shopWid);
    }
    if (!Double.isFinite(shopLen)
        || !Double.isFinite(shopWid)
        || shopLen <= 1.0
        || shopWid <= 1.0) {
      DriverStation.reportWarning(
          "Invalid FluxFig shop dimensions ("
              + shopLen
              + "m x "
              + shopWid
              + "m <= 1.0m); falling back to 5.0m x 3.0m.",
          false);
      shopLen = FieldPositions.SHOP_LENGTH_METERS;
      shopWid = FieldPositions.SHOP_WIDTH_METERS;
    }

    return new FieldFrame(
        coordSys,
        profile,
        fieldLen,
        fieldWid,
        -shopLen * 0.5,
        shopLen * 0.5,
        -shopWid * 0.5,
        shopWid * 0.5);
  }

  private static double safeReadDouble(FluxFig fig, String key, double fallback) {
    try {
      double val = fig.getDouble(key);
      return Double.isFinite(val) ? val : fallback;
    } catch (RuntimeException e) {
      DriverStation.reportWarning(
          "Failed to parse FluxFig parameter '" + key + "': " + e.getMessage(), false);
      return fallback;
    }
  }

  public double halfFieldLengthMeters() {
    return fieldLengthMeters * 0.5;
  }

  public double halfFieldWidthMeters() {
    return fieldWidthMeters * 0.5;
  }

  public double shopLengthMeters() {
    return shopMaxX - shopMinX;
  }

  public double shopWidthMeters() {
    return shopMaxY - shopMinY;
  }

  /**
   * Returns the active field profile, automatically forcing {@link FieldProfile#FULL_FIELD} when
   * connected to FMS at competition.
   */
  public FieldProfile effectiveFieldProfile() {
    return DriverStation.isFMSAttached() ? FieldProfile.FULL_FIELD : fieldProfile;
  }

  public FieldFrame withCoordinateSystem(CoordinateSystem system) {
    return new FieldFrame(
        (system != null) ? system : CoordinateSystem.WALL_BLUE_2026,
        fieldProfile,
        fieldLengthMeters,
        fieldWidthMeters,
        shopMinX,
        shopMaxX,
        shopMinY,
        shopMaxY);
  }

  public FieldFrame withFieldProfile(FieldProfile profile) {
    return new FieldFrame(
        coordinateSystem,
        (profile != null) ? profile : FieldProfile.FULL_FIELD,
        fieldLengthMeters,
        fieldWidthMeters,
        shopMinX,
        shopMaxX,
        shopMinY,
        shopMaxY);
  }

  public FieldFrame withShopDimensions(double lengthMeters, double widthMeters) {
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
    return new FieldFrame(
        coordinateSystem,
        fieldProfile,
        fieldLengthMeters,
        fieldWidthMeters,
        -lengthMeters * 0.5,
        lengthMeters * 0.5,
        -widthMeters * 0.5,
        widthMeters * 0.5);
  }

  public FieldFrame withCustomArenaBounds(double minX, double maxX, double minY, double maxY) {
    return new FieldFrame(
        coordinateSystem,
        fieldProfile,
        fieldLengthMeters,
        fieldWidthMeters,
        minX,
        maxX,
        minY,
        maxY);
  }

  public FieldFrame withFieldDimensions(double lengthMeters, double widthMeters) {
    return new FieldFrame(
        coordinateSystem,
        fieldProfile,
        lengthMeters,
        widthMeters,
        shopMinX,
        shopMaxX,
        shopMinY,
        shopMaxY);
  }

  /** Converts a Pose2d from 2026 Wall/Blue origin to 2027 Center/Red origin. */
  public Pose2d wallBlueToCenterRed(Pose2d wallBlue) {
    double cx = halfFieldLengthMeters() - wallBlue.getX();
    double cy = halfFieldWidthMeters() - wallBlue.getY();
    return new Pose2d(new Translation2d(cx, cy), wallBlue.getRotation().plus(Rotation2d.kPi));
  }

  /** Converts a Pose2d from 2027 Center/Red origin back to 2026 Wall/Blue origin. */
  public Pose2d centerRedToWallBlue(Pose2d centerRed) {
    double wx = halfFieldLengthMeters() - centerRed.getX();
    double wy = halfFieldWidthMeters() - centerRed.getY();
    return new Pose2d(new Translation2d(wx, wy), centerRed.getRotation().plus(Rotation2d.kPi));
  }

  /** Converts a canonical 2026 Wall/Blue pose into this frame's {@link CoordinateSystem}. */
  public Pose2d fromWallBlue(Pose2d wallBluePose) {
    return (coordinateSystem == CoordinateSystem.CENTER_RED_2027)
        ? wallBlueToCenterRed(wallBluePose)
        : wallBluePose;
  }

  /** Converts a canonical 2026 Wall/Blue translation into this frame's {@link CoordinateSystem}. */
  public Translation2d fromWallBlue(Translation2d wallBlueTranslation) {
    if (coordinateSystem == CoordinateSystem.WALL_BLUE_2026) {
      return wallBlueTranslation;
    }
    return new Translation2d(
        halfFieldLengthMeters() - wallBlueTranslation.getX(),
        halfFieldWidthMeters() - wallBlueTranslation.getY());
  }

  /** Converts a pose from this frame's {@link CoordinateSystem} back to 2026 Wall/Blue. */
  public Pose2d toWallBlue(Pose2d activePose) {
    return (coordinateSystem == CoordinateSystem.CENTER_RED_2027)
        ? centerRedToWallBlue(activePose)
        : activePose;
  }

  /**
   * Returns true if {@code (x, y)} lies inside the active field/shop bounds expanded by {@code
   * marginMeters} (negative {@code marginMeters} insets the boundary inward). Rejects non-finite
   * inputs.
   */
  public boolean isInsideField(double x, double y, double marginMeters) {
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(marginMeters)) {
      return false;
    }
    FieldProfile profile = effectiveFieldProfile();
    if (profile == FieldProfile.SHOP_5X3) {
      return x >= (shopMinX - marginMeters)
          && x <= (shopMaxX + marginMeters)
          && y >= (shopMinY - marginMeters)
          && y <= (shopMaxY + marginMeters);
    }
    double blueX =
        (coordinateSystem == CoordinateSystem.CENTER_RED_2027) ? (halfFieldLengthMeters() - x) : x;
    double blueY =
        (coordinateSystem == CoordinateSystem.CENTER_RED_2027) ? (halfFieldWidthMeters() - y) : y;

    double minX = (profile == FieldProfile.HALF_FIELD_RED) ? halfFieldLengthMeters() : 0.0;
    double maxX =
        (profile == FieldProfile.HALF_FIELD_BLUE) ? halfFieldLengthMeters() : fieldLengthMeters;
    return blueX >= (minX - marginMeters)
        && blueX <= (maxX + marginMeters)
        && blueY >= -marginMeters
        && blueY <= (fieldWidthMeters + marginMeters);
  }

  /**
   * Resolves whether Red Alliance applies for this frame (honoring half-field profiles and FMS).
   */
  public boolean isRedAlliance() {
    FieldProfile profile = effectiveFieldProfile();
    if (profile == FieldProfile.HALF_FIELD_BLUE) {
      return false;
    }
    if (profile == FieldProfile.HALF_FIELD_RED) {
      return true;
    }
    Boolean override = FieldPositions.getAllianceOverrideInternal();
    if (override != null && !DriverStation.isFMSAttached()) {
      return override;
    }
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
  }

  /**
   * Mirrors a pose across the 2026 REBUILT field using exact 180-degree rotational symmetry {@code
   * (L - x, W - y, theta + pi)} in {@code WALL_BLUE_2026} and {@code (-x, -y, theta + pi)} in
   * {@code CENTER_RED_2027}.
   */
  public Pose2d mirrorRotational(Pose2d pose) {
    if (coordinateSystem == CoordinateSystem.CENTER_RED_2027) {
      return new Pose2d(-pose.getX(), -pose.getY(), pose.getRotation().plus(Rotation2d.kPi));
    }
    return new Pose2d(
        fieldLengthMeters - pose.getX(),
        fieldWidthMeters - pose.getY(),
        pose.getRotation().plus(Rotation2d.kPi));
  }

  /**
   * Mirrors a translation across the 2026 REBUILT field using exact 180-degree rotational symmetry.
   */
  public Translation2d mirrorRotational(Translation2d translation) {
    if (coordinateSystem == CoordinateSystem.CENTER_RED_2027) {
      return new Translation2d(-translation.getX(), -translation.getY());
    }
    return new Translation2d(
        fieldLengthMeters - translation.getX(), fieldWidthMeters - translation.getY());
  }

  /**
   * Explicitly reflects a pose across midfield in X only: {@code (L - x, y, pi - theta)} in {@code
   * WALL_BLUE_2026} and {@code (-x, y, pi - theta)} in {@code CENTER_RED_2027}.
   */
  public Pose2d mirrorReflection(Pose2d pose) {
    Rotation2d reflectedHeading = Rotation2d.kPi.minus(pose.getRotation());
    if (coordinateSystem == CoordinateSystem.CENTER_RED_2027) {
      return new Pose2d(-pose.getX(), pose.getY(), reflectedHeading);
    }
    return new Pose2d(fieldLengthMeters - pose.getX(), pose.getY(), reflectedHeading);
  }

  /** Resolves a canonical Blue-alliance pose (in Wall/Blue) for the active alliance and frame. */
  public Pose2d forAlliance(Pose2d blueWallPose) {
    Pose2d active = fromWallBlue(blueWallPose);
    return isRedAlliance() ? mirrorRotational(active) : active;
  }

  /** Resolves a canonical Blue-alliance translation (in Wall/Blue) for the active alliance. */
  public Translation2d forAlliance(Translation2d blueWallTranslation) {
    Translation2d active = fromWallBlue(blueWallTranslation);
    return isRedAlliance() ? mirrorRotational(active) : active;
  }

  /** Returns the operator forward heading for the current alliance in this coordinate system. */
  public Rotation2d operatorForward() {
    boolean red = isRedAlliance();
    if (coordinateSystem == CoordinateSystem.CENTER_RED_2027) {
      return red ? Rotation2d.kZero : Rotation2d.kPi;
    }
    return red ? Rotation2d.kPi : Rotation2d.kZero;
  }

  /** Configures an {@link AprilTagFieldLayout} origin to match this frame's coordinate system. */
  public AprilTagFieldLayout configureLayoutOrigin(AprilTagFieldLayout layout) {
    if (coordinateSystem == CoordinateSystem.CENTER_RED_2027) {
      layout.setOrigin(
          new Pose3d(
              halfFieldLengthMeters(),
              halfFieldWidthMeters(),
              0.0,
              new Rotation3d(0.0, 0.0, Math.PI)));
    } else {
      layout.setOrigin(new Pose3d());
    }
    return layout;
  }
}
