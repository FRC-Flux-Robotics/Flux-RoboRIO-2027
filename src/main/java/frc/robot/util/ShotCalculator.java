package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.fluxfig.FluxFig;
import frc.robot.Superstructure;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;

/**
 * 2026 {@code FUEL}-only Shoot-on-the-Move ballistic solver (Team 254 / 1678 pattern) using WPILib
 * {@link InterpolatingDoubleTreeMap} tables populated from {@code range_table.csv} and iterative
 * time-of-flight velocity lead compensation {@code p_virtual = p_target - v_robot * t_flight}.
 *
 * <p>Guards empty tables and non-finite inputs cleanly (never throwing {@link NullPointerException}
 * when {@code range_table.csv} is empty) and clamps output setpoints to {@link
 * Superstructure#MAX_SHOOTER_RPS} and {@link Superstructure#HOOD_MAX_ROT}.
 */
public class ShotCalculator {

  /** Complete Shoot-on-the-Move aiming and mechanism setpoint solution. */
  public record ShotSolution(
      Rotation2d driveAimHeading,
      double effectiveDistanceMeters,
      double shooterRps,
      double hoodRotations,
      double timeOfFlightSeconds,
      double headingFeedforwardRadPerSec) {}

  private final InterpolatingDoubleTreeMap shooterRpsMap = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap hoodRotMap = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap tofSecondsMap = new InterpolatingDoubleTreeMap();
  private final TreeSet<Double> sortedDistances = new TreeSet<>();
  private double minDistMeters = Double.POSITIVE_INFINITY;
  private double maxDistMeters = 0.0;

  public ShotCalculator() {}

  /** Populates the interpolation maps from a {@link FluxFig} {@code range_table.csv} table. */
  public static ShotCalculator fromFluxFig(FluxFig fig) {
    ShotCalculator calc = new ShotCalculator();
    if (fig == null) {
      return calc;
    }
    List<Map<String, String>> rows = fig.getTable("range_table");
    if (rows == null || rows.isEmpty()) {
      DriverStation.reportWarning(
          "ShotCalculator: range_table.csv is empty; shot calculations will fail closed.", false);
      return calc;
    }
    for (Map<String, String> row : rows) {
      String distRaw = row.get("distanceMeters");
      String rpsRaw = row.get("shooterRps");
      String hoodRaw = row.get("hoodRotations");
      String tofRaw =
          row.containsKey("timeOfFlightSec")
              ? row.get("timeOfFlightSec")
              : row.get("timeOfFlightSeconds");
      if (distRaw == null
          || rpsRaw == null
          || hoodRaw == null
          || tofRaw == null
          || distRaw.isBlank()
          || rpsRaw.isBlank()
          || hoodRaw.isBlank()
          || tofRaw.isBlank()) {
        DriverStation.reportWarning(
            "ShotCalculator: skipping incomplete range_table.csv row: " + row, false);
        continue;
      }
      try {
        double dist = Double.parseDouble(distRaw.trim());
        double rps = Double.parseDouble(rpsRaw.trim());
        double hood = Double.parseDouble(hoodRaw.trim());
        double tof = Double.parseDouble(tofRaw.trim());
        calc.addPoint(dist, rps, hood, tof);
      } catch (NumberFormatException ex) {
        DriverStation.reportWarning(
            "ShotCalculator: skipping malformed range_table.csv row (" + ex.getMessage() + ")",
            false);
      }
    }
    return calc;
  }

  public void addPoint(
      double distanceMeters, double shooterRps, double hoodRotations, double timeOfFlightSeconds) {
    if (!Double.isFinite(distanceMeters)
        || distanceMeters <= 0.0
        || !Double.isFinite(shooterRps)
        || shooterRps < 0.0
        || !Double.isFinite(hoodRotations)
        || !Double.isFinite(timeOfFlightSeconds)
        || timeOfFlightSeconds < 0.0) {
      DriverStation.reportWarning(
          "ShotCalculator: rejecting invalid range_table point (dist="
              + distanceMeters
              + ", rps="
              + shooterRps
              + ", hood="
              + hoodRotations
              + ", tof="
              + timeOfFlightSeconds
              + ")",
          false);
      return;
    }
    double safeRps = MathUtil.clamp(shooterRps, 0.0, Superstructure.MAX_SHOOTER_RPS);
    double safeHood = MathUtil.clamp(hoodRotations, 0.0, Superstructure.HOOD_MAX_ROT);
    shooterRpsMap.put(distanceMeters, safeRps);
    hoodRotMap.put(distanceMeters, safeHood);
    tofSecondsMap.put(distanceMeters, timeOfFlightSeconds);
    sortedDistances.add(distanceMeters);
    minDistMeters = Math.min(minDistMeters, distanceMeters);
    maxDistMeters = Math.max(maxDistMeters, distanceMeters);
  }

  public boolean isEmpty() {
    return sortedDistances.isEmpty();
  }

  public double getMinDistanceMeters() {
    return sortedDistances.isEmpty() ? 0.0 : minDistMeters;
  }

  public double getMaxDistanceMeters() {
    return sortedDistances.isEmpty() ? 0.0 : maxDistMeters;
  }

  /**
   * Returns a stationary preset queried from {@code range_table.csv} at {@code distanceMeters}, or
   * a safe zero solution when the table is empty or {@code distanceMeters} is non-finite.
   */
  public ShotSolution getPresetAtDistance(double distanceMeters) {
    if (sortedDistances.isEmpty() || !Double.isFinite(distanceMeters) || distanceMeters <= 0.0) {
      return new ShotSolution(Rotation2d.kZero, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    double clampedDist = MathUtil.clamp(distanceMeters, minDistMeters, maxDistMeters);
    Double rps = shooterRpsMap.get(clampedDist);
    Double hood = hoodRotMap.get(clampedDist);
    Double tof = tofSecondsMap.get(clampedDist);
    if (rps == null || hood == null || tof == null) {
      return new ShotSolution(Rotation2d.kZero, clampedDist, 0.0, 0.0, 0.0, 0.0);
    }
    return new ShotSolution(
        Rotation2d.kZero,
        clampedDist,
        MathUtil.clamp(rps, 0.0, Superstructure.MAX_SHOOTER_RPS),
        MathUtil.clamp(hood, 0.0, Superstructure.HOOD_MAX_ROT),
        Math.max(0.0, tof),
        0.0);
  }

  /** Returns the closest-range preset row from {@code range_table.csv}. */
  public ShotSolution getShortRangePreset() {
    return sortedDistances.isEmpty()
        ? new ShotSolution(Rotation2d.kZero, 0.0, 0.0, 0.0, 0.0, 0.0)
        : getPresetAtDistance(sortedDistances.first());
  }

  /** Returns the median-distance preset row from {@code range_table.csv}. */
  public ShotSolution getMidRangePreset() {
    if (sortedDistances.isEmpty()) {
      return new ShotSolution(Rotation2d.kZero, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
    List<Double> ordered = new ArrayList<>(sortedDistances);
    return getPresetAtDistance(ordered.get(ordered.size() / 2));
  }

  /** Returns the farthest-range preset row from {@code range_table.csv}. */
  public ShotSolution getLongRangePreset() {
    return sortedDistances.isEmpty()
        ? new ShotSolution(Rotation2d.kZero, 0.0, 0.0, 0.0, 0.0, 0.0)
        : getPresetAtDistance(sortedDistances.last());
  }

  /**
   * Computes a velocity-compensated Shoot-on-the-Move solution given current robot pose, field
   * velocity, and target translation.
   */
  public ShotSolution calculate(
      Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Translation2d targetPosition) {
    Pose2d safePose = (robotPose != null) ? robotPose : Pose2d.kZero;
    ChassisSpeeds safeSpeeds =
        (fieldRelativeSpeeds != null) ? fieldRelativeSpeeds : new ChassisSpeeds();
    if (targetPosition == null
        || !Double.isFinite(safePose.getX())
        || !Double.isFinite(safePose.getY())
        || !Double.isFinite(safePose.getRotation().getRadians())
        || !Double.isFinite(targetPosition.getX())
        || !Double.isFinite(targetPosition.getY())
        || !Double.isFinite(safeSpeeds.vxMetersPerSecond)
        || !Double.isFinite(safeSpeeds.vyMetersPerSecond)) {
      return new ShotSolution(Rotation2d.kZero, 0.0, 0.0, 0.0, 0.0, 0.0);
    }

    Translation2d robotPos = safePose.getTranslation();
    Translation2d toTarget = targetPosition.minus(robotPos);
    double staticDist = Math.max(1e-4, toTarget.getNorm());

    if (sortedDistances.isEmpty()) {
      return new ShotSolution(safePose.getRotation(), staticDist, 0.0, 0.0, 0.0, 0.0);
    }

    Double initialTof = tofSecondsMap.get(staticDist);
    if (initialTof == null || !Double.isFinite(initialTof)) {
      return new ShotSolution(safePose.getRotation(), staticDist, 0.0, 0.0, 0.0, 0.0);
    }
    double tof = Math.max(0.0, initialTof);
    Translation2d virtualTarget = targetPosition;
    double effectiveDist = staticDist;

    // 3-step fixed-point lookahead iteration for p_virtual = p_target - v_robot * t_flight
    for (int i = 0; i < 3; i++) {
      Translation2d leadOffset =
          new Translation2d(safeSpeeds.vxMetersPerSecond * tof, safeSpeeds.vyMetersPerSecond * tof);
      virtualTarget = targetPosition.minus(leadOffset);
      effectiveDist = Math.max(1e-4, virtualTarget.minus(robotPos).getNorm());
      Double nextTof = tofSecondsMap.get(effectiveDist);
      if (nextTof == null || !Double.isFinite(nextTof)) {
        break;
      }
      tof = Math.max(0.0, nextTof);
    }

    Translation2d aimVector = virtualTarget.minus(robotPos);
    Rotation2d aimHeading =
        (aimVector.getNorm() > 1e-4)
            ? new Rotation2d(aimVector.getX(), aimVector.getY())
            : safePose.getRotation();

    // Angular velocity feedforward d(theta)/dt = (r x (-v_robot)) / |r|^2
    double rx = aimVector.getX();
    double ry = aimVector.getY();
    double rSq = Math.max(0.25, rx * rx + ry * ry);
    double omegaFf =
        (rx * (-safeSpeeds.vyMetersPerSecond) - ry * (-safeSpeeds.vxMetersPerSecond)) / rSq;
    if (!Double.isFinite(omegaFf)) {
      omegaFf = 0.0;
    }

    Double rps = shooterRpsMap.get(effectiveDist);
    Double hood = hoodRotMap.get(effectiveDist);
    double safeRps =
        (rps != null && Double.isFinite(rps))
            ? MathUtil.clamp(rps, 0.0, Superstructure.MAX_SHOOTER_RPS)
            : 0.0;
    double safeHood =
        (hood != null && Double.isFinite(hood))
            ? MathUtil.clamp(hood, 0.0, Superstructure.HOOD_MAX_ROT)
            : 0.0;

    return new ShotSolution(aimHeading, effectiveDist, safeRps, safeHood, tof, omegaFf);
  }

  public boolean isInRange(double distanceMeters) {
    return !sortedDistances.isEmpty()
        && Double.isFinite(distanceMeters)
        && distanceMeters >= minDistMeters
        && distanceMeters <= maxDistMeters;
  }
}
