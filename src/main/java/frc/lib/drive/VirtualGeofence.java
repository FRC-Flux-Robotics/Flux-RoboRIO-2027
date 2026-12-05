package frc.lib.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.CoordinateSystem;
import frc.lib.util.FieldPositions.FieldProfile;

/**
 * Kinematic braking barrier and Dead-Man watchdog for confined shop/arena ({@link
 * FieldProfile#SHOP_5X3}) and half-field practice ({@link FieldProfile#HALF_FIELD_BLUE}, {@link
 * FieldProfile#HALF_FIELD_RED}).
 *
 * <p>Fails closed to zero velocity on non-finite pose, velocity, tag-age ({@code NaN}/negative), or
 * arena bounds, subtracting the {@code 0.85 m} bumper + wall safety clearance from each wall.
 */
public final class VirtualGeofence {
  public static final double TOTAL_CLEARANCE_METERS = 0.85;
  public static final double SAFE_HALF_X_METERS = 1.65;
  public static final double SAFE_HALF_Y_METERS = 0.65;
  public static final double SAFE_BRAKE_DECEL_MPS2 = 4.5;
  public static final double LATENCY_LOOKAHEAD_SEC = 0.040;
  public static final double MAX_TAG_AGE_SEC = 0.500;

  private VirtualGeofence() {}

  /**
   * Clamps field-relative velocity commands against the active shop/arena bounds in {@link
   * FieldPositions#getActiveFrame()}.
   */
  public static ChassisSpeeds clampFieldSpeeds(
      double robotX,
      double robotY,
      ChassisSpeeds desiredFieldSpeeds,
      boolean deadManHeld,
      double lastTagSightAgeSec) {
    return clampFieldSpeeds(
        robotX,
        robotY,
        desiredFieldSpeeds,
        deadManHeld,
        lastTagSightAgeSec,
        FieldPositions.getActiveFrame());
  }

  /**
   * Clamps field-relative velocity commands so the robot can never cross the active shop/arena
   * virtual wall boundaries in {@code frame}, failing closed on {@code NaN}/non-finite inputs.
   */
  public static ChassisSpeeds clampFieldSpeeds(
      double robotX,
      double robotY,
      ChassisSpeeds desiredFieldSpeeds,
      boolean deadManHeld,
      double lastTagSightAgeSec,
      FieldFrame frame) {
    if (!deadManHeld
        || frame == null
        || !Double.isFinite(lastTagSightAgeSec)
        || lastTagSightAgeSec < 0.0
        || lastTagSightAgeSec > MAX_TAG_AGE_SEC
        || !isFiniteRobotAndSpeeds(robotX, robotY, desiredFieldSpeeds)) {
      return new ChassisSpeeds(0.0, 0.0, 0.0);
    }

    double safeMinX = frame.shopMinX() + TOTAL_CLEARANCE_METERS;
    double safeMaxX = frame.shopMaxX() - TOTAL_CLEARANCE_METERS;
    double safeMinY = frame.shopMinY() + TOTAL_CLEARANCE_METERS;
    double safeMaxY = frame.shopMaxY() - TOTAL_CLEARANCE_METERS;

    double vx = clampAxisRange(robotX, safeMinX, safeMaxX, desiredFieldSpeeds.vxMetersPerSecond);
    double vy = clampAxisRange(robotY, safeMinY, safeMaxY, desiredFieldSpeeds.vyMetersPerSecond);
    return new ChassisSpeeds(vx, vy, desiredFieldSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Clamps field-relative speeds according to {@code frame}'s effective {@link FieldProfile}
   * ({@code FULL_FIELD}, {@code SHOP_5X3}, {@code HALF_FIELD_BLUE}, or {@code HALF_FIELD_RED}).
   */
  public static ChassisSpeeds clampProfileSpeeds(
      double robotX,
      double robotY,
      ChassisSpeeds desiredFieldSpeeds,
      boolean deadManHeld,
      double lastTagSightAgeSec,
      FieldFrame frame) {
    FieldFrame activeFrame = (frame != null) ? frame : FieldPositions.getActiveFrame();
    if (!isFiniteRobotAndSpeeds(robotX, robotY, desiredFieldSpeeds)) {
      return new ChassisSpeeds(0.0, 0.0, 0.0);
    }
    FieldProfile profile = activeFrame.effectiveFieldProfile();
    if (profile == FieldProfile.FULL_FIELD) {
      return desiredFieldSpeeds;
    }
    if (profile == FieldProfile.SHOP_5X3) {
      return clampFieldSpeeds(
          robotX, robotY, desiredFieldSpeeds, deadManHeld, lastTagSightAgeSec, activeFrame);
    }

    double minX;
    double maxX;
    double minY;
    double maxY;
    double halfL = activeFrame.halfFieldLengthMeters();
    double halfW = activeFrame.halfFieldWidthMeters();
    if (activeFrame.coordinateSystem() == CoordinateSystem.CENTER_RED_2027) {
      minY = -halfW + TOTAL_CLEARANCE_METERS;
      maxY = halfW - TOTAL_CLEARANCE_METERS;
      if (profile == FieldProfile.HALF_FIELD_BLUE) {
        minX = TOTAL_CLEARANCE_METERS;
        maxX = halfL - TOTAL_CLEARANCE_METERS;
      } else {
        minX = -halfL + TOTAL_CLEARANCE_METERS;
        maxX = -TOTAL_CLEARANCE_METERS;
      }
    } else {
      minY = TOTAL_CLEARANCE_METERS;
      maxY = activeFrame.fieldWidthMeters() - TOTAL_CLEARANCE_METERS;
      if (profile == FieldProfile.HALF_FIELD_BLUE) {
        minX = TOTAL_CLEARANCE_METERS;
        maxX = halfL - TOTAL_CLEARANCE_METERS;
      } else {
        minX = halfL + TOTAL_CLEARANCE_METERS;
        maxX = activeFrame.fieldLengthMeters() - TOTAL_CLEARANCE_METERS;
      }
    }

    double vx = clampAxisRange(robotX, minX, maxX, desiredFieldSpeeds.vxMetersPerSecond);
    double vy = clampAxisRange(robotY, minY, maxY, desiredFieldSpeeds.vyMetersPerSecond);
    return new ChassisSpeeds(vx, vy, desiredFieldSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Backward-compatible profile clamp overload taking explicit {@link CoordinateSystem} &amp;
   * {@link FieldProfile}.
   */
  public static ChassisSpeeds clampProfileSpeeds(
      double robotX,
      double robotY,
      ChassisSpeeds desiredFieldSpeeds,
      boolean deadManHeld,
      double lastTagSightAgeSec,
      CoordinateSystem coordSys,
      FieldProfile profile) {
    FieldFrame frame =
        FieldPositions.getActiveFrame().withCoordinateSystem(coordSys).withFieldProfile(profile);
    return clampProfileSpeeds(
        robotX, robotY, desiredFieldSpeeds, deadManHeld, lastTagSightAgeSec, frame);
  }

  private static boolean isFiniteRobotAndSpeeds(
      double robotX, double robotY, ChassisSpeeds speeds) {
    return speeds != null
        && Double.isFinite(robotX)
        && Double.isFinite(robotY)
        && Double.isFinite(speeds.vxMetersPerSecond)
        && Double.isFinite(speeds.vyMetersPerSecond)
        && Double.isFinite(speeds.omegaRadiansPerSecond);
  }

  private static double clampAxisRange(
      double pos, double minBound, double maxBound, double vDesired) {
    if (!Double.isFinite(pos)
        || !Double.isFinite(minBound)
        || !Double.isFinite(maxBound)
        || !Double.isFinite(vDesired)
        || maxBound <= minBound) {
      return 0.0;
    }
    if (vDesired > 0.0) {
      double distToWall = maxBound - pos - vDesired * LATENCY_LOOKAHEAD_SEC;
      double vMax = Math.sqrt(2.0 * SAFE_BRAKE_DECEL_MPS2 * Math.max(0.0, distToWall));
      return Math.min(vDesired, vMax);
    } else if (vDesired < 0.0) {
      double distToWall = pos - minBound - (-vDesired) * LATENCY_LOOKAHEAD_SEC;
      double vMax = Math.sqrt(2.0 * SAFE_BRAKE_DECEL_MPS2 * Math.max(0.0, distToWall));
      return Math.max(vDesired, -vMax);
    }
    return 0.0;
  }
}
