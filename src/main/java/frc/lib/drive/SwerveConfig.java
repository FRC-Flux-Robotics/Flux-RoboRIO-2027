package frc.lib.drive;

import edu.wpi.first.math.geometry.Translation2d;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import java.util.List;
import java.util.Map;

/**
 * Immutable swerve drivetrain configuration record (chassis geometry, gear ratios, CAN bus, Pigeon
 * 2 ID, 4 corner module definitions, current limits, and PathPlanner physical mass/MOI/COF)
 * constructible from {@link FluxFig} ({@code parameters.csv}, {@code mechanisms.csv}, and {@code
 * swerve_modules.csv}).
 */
public record SwerveConfig(
    String canBus,
    int pigeonId,
    double trackWidthMeters,
    double wheelBaseMeters,
    double wheelRadiusMeters,
    double driveGearRatio,
    double turnGearRatio,
    double maxLinearSpeedMps,
    double maxAngularSpeedRadPerSec,
    double driveStatorLimitAmps,
    double driveSupplyLimitAmps,
    double driveSlipCurrentAmps,
    double turnStatorLimitAmps,
    double turnSupplyLimitAmps,
    double driveKp,
    double driveKi,
    double driveKd,
    double driveKs,
    double driveKv,
    double driveKa,
    double turnKp,
    double turnKd,
    CornerConfig[] corners,
    double odometryFrequencyHz,
    double couplingRatio,
    double robotMassKg,
    double robotMoiKgM2,
    double wheelCof) {

  /** Default CTRE coaxial swerve azimuth-to-drive coupling gear ratio (4.5:1 on MK4i/MK4n). */
  public static final double DEFAULT_COUPLING_RATIO = 4.5;

  public static final double DEFAULT_ROBOT_MASS_KG = 58.0;
  public static final double DEFAULT_ROBOT_MOI_KGM2 = 5.8;
  public static final double DEFAULT_WHEEL_COF = 1.0;

  public SwerveConfig {
    if (canBus == null || canBus.isBlank()) {
      throw new IllegalArgumentException("SwerveConfig canBus must not be blank");
    }
    if (pigeonId < 0) {
      throw new IllegalArgumentException(
          "SwerveConfig pigeonId must be >= 0 (got " + pigeonId + ")");
    }
    requirePositiveFinite("trackWidthMeters", trackWidthMeters);
    requirePositiveFinite("wheelBaseMeters", wheelBaseMeters);
    requirePositiveFinite("wheelRadiusMeters", wheelRadiusMeters);
    requirePositiveFinite("driveGearRatio", driveGearRatio);
    requirePositiveFinite("turnGearRatio", turnGearRatio);
    requirePositiveFinite("maxLinearSpeedMps", maxLinearSpeedMps);
    requirePositiveFinite("maxAngularSpeedRadPerSec", maxAngularSpeedRadPerSec);
    requirePositiveFinite("driveStatorLimitAmps", driveStatorLimitAmps);
    requirePositiveFinite("driveSupplyLimitAmps", driveSupplyLimitAmps);
    requirePositiveFinite("driveSlipCurrentAmps", driveSlipCurrentAmps);
    requirePositiveFinite("turnStatorLimitAmps", turnStatorLimitAmps);
    requirePositiveFinite("turnSupplyLimitAmps", turnSupplyLimitAmps);
    if (driveStatorLimitAmps > 60.0 || driveSlipCurrentAmps > 60.0) {
      throw new IllegalArgumentException(
          "Swerve stator/slip current limit must be <= 60.0A to prevent brownouts (stator="
              + driveStatorLimitAmps
              + "A, slip="
              + driveSlipCurrentAmps
              + "A)");
    }
    if (driveSupplyLimitAmps > 40.0) {
      throw new IllegalArgumentException(
          "Swerve drive supply current limit must be <= 40.0A to prevent breaker trips (got "
              + driveSupplyLimitAmps
              + "A)");
    }
    requireNonNegativeFinite("driveKp", driveKp);
    requireNonNegativeFinite("driveKi", driveKi);
    requireNonNegativeFinite("driveKd", driveKd);
    requireNonNegativeFinite("driveKs", driveKs);
    requireNonNegativeFinite("driveKv", driveKv);
    requireNonNegativeFinite("driveKa", driveKa);
    requireNonNegativeFinite("turnKp", turnKp);
    requireNonNegativeFinite("turnKd", turnKd);
    if (corners == null || corners.length != 4) {
      throw new IllegalArgumentException("SwerveConfig requires exactly 4 CornerConfig entries");
    }
    for (int i = 0; i < corners.length; i++) {
      if (corners[i] == null) {
        throw new IllegalArgumentException("SwerveConfig corner[" + i + "] must not be null");
      }
    }
    requirePositiveFinite("odometryFrequencyHz", odometryFrequencyHz);
    requireNonNegativeFinite("couplingRatio", couplingRatio);
    requirePositiveFinite("robotMassKg", robotMassKg);
    requirePositiveFinite("robotMoiKgM2", robotMoiKgM2);
    requirePositiveFinite("wheelCof", wheelCof);
  }

  private static void requirePositiveFinite(String name, double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(
          "SwerveConfig " + name + " must be finite and > 0 (got " + value + ")");
    }
  }

  private static void requireNonNegativeFinite(String name, double value) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(
          "SwerveConfig " + name + " must be finite and >= 0 (got " + value + ")");
    }
  }

  public SwerveConfig(
      String canBus,
      int pigeonId,
      double trackWidthMeters,
      double wheelBaseMeters,
      double wheelRadiusMeters,
      double driveGearRatio,
      double turnGearRatio,
      double maxLinearSpeedMps,
      double maxAngularSpeedRadPerSec,
      double driveStatorLimitAmps,
      double driveSupplyLimitAmps,
      double driveSlipCurrentAmps,
      double turnStatorLimitAmps,
      double turnSupplyLimitAmps,
      double driveKp,
      double driveKi,
      double driveKd,
      double driveKs,
      double driveKv,
      double driveKa,
      double turnKp,
      double turnKd,
      CornerConfig[] corners,
      double odometryFrequencyHz,
      double couplingRatio) {
    this(
        canBus,
        pigeonId,
        trackWidthMeters,
        wheelBaseMeters,
        wheelRadiusMeters,
        driveGearRatio,
        turnGearRatio,
        maxLinearSpeedMps,
        maxAngularSpeedRadPerSec,
        driveStatorLimitAmps,
        driveSupplyLimitAmps,
        driveSlipCurrentAmps,
        turnStatorLimitAmps,
        turnSupplyLimitAmps,
        driveKp,
        driveKi,
        driveKd,
        driveKs,
        driveKv,
        driveKa,
        turnKp,
        turnKd,
        corners,
        odometryFrequencyHz,
        couplingRatio,
        DEFAULT_ROBOT_MASS_KG,
        DEFAULT_ROBOT_MOI_KGM2,
        DEFAULT_WHEEL_COF);
  }

  public SwerveConfig(
      String canBus,
      int pigeonId,
      double trackWidthMeters,
      double wheelBaseMeters,
      double wheelRadiusMeters,
      double driveGearRatio,
      double turnGearRatio,
      double maxLinearSpeedMps,
      double maxAngularSpeedRadPerSec,
      double driveStatorLimitAmps,
      double driveSupplyLimitAmps,
      double driveSlipCurrentAmps,
      double turnStatorLimitAmps,
      double turnSupplyLimitAmps,
      double driveKp,
      double driveKi,
      double driveKd,
      double driveKs,
      double driveKv,
      double driveKa,
      double turnKp,
      double turnKd,
      CornerConfig[] corners,
      double odometryFrequencyHz) {
    this(
        canBus,
        pigeonId,
        trackWidthMeters,
        wheelBaseMeters,
        wheelRadiusMeters,
        driveGearRatio,
        turnGearRatio,
        maxLinearSpeedMps,
        maxAngularSpeedRadPerSec,
        driveStatorLimitAmps,
        driveSupplyLimitAmps,
        driveSlipCurrentAmps,
        turnStatorLimitAmps,
        turnSupplyLimitAmps,
        driveKp,
        driveKi,
        driveKd,
        driveKs,
        driveKv,
        driveKa,
        turnKp,
        turnKd,
        corners,
        odometryFrequencyHz,
        DEFAULT_COUPLING_RATIO);
  }

  public SwerveConfig(
      String canBus,
      int pigeonId,
      double trackWidthMeters,
      double wheelBaseMeters,
      double wheelRadiusMeters,
      double driveGearRatio,
      double turnGearRatio,
      double maxLinearSpeedMps,
      double maxAngularSpeedRadPerSec,
      double driveStatorLimitAmps,
      double driveSupplyLimitAmps,
      double driveSlipCurrentAmps,
      double turnStatorLimitAmps,
      double turnSupplyLimitAmps,
      double driveKp,
      double driveKi,
      double driveKd,
      double driveKs,
      double driveKv,
      double driveKa,
      double turnKp,
      double turnKd,
      CornerConfig[] corners) {
    this(
        canBus,
        pigeonId,
        trackWidthMeters,
        wheelBaseMeters,
        wheelRadiusMeters,
        driveGearRatio,
        turnGearRatio,
        maxLinearSpeedMps,
        maxAngularSpeedRadPerSec,
        driveStatorLimitAmps,
        driveSupplyLimitAmps,
        driveSlipCurrentAmps,
        turnStatorLimitAmps,
        turnSupplyLimitAmps,
        driveKp,
        driveKi,
        driveKd,
        driveKs,
        driveKv,
        driveKa,
        turnKp,
        turnKd,
        corners,
        PhoenixOdometryThread.resolveFrequencyHz(canBus, 0.0),
        DEFAULT_COUPLING_RATIO);
  }

  /**
   * Per-corner swerve module hardware IDs, encoder offset, drive/steer inversion flags, and chassis
   * translation.
   */
  public record CornerConfig(
      String name,
      int driveMotorId,
      int turnMotorId,
      int cancoderId,
      double encoderOffsetRot,
      boolean invertDrive,
      boolean invertTurn,
      Translation2d moduleTranslation) {

    public CornerConfig {
      if (name == null || name.isBlank()) {
        throw new IllegalArgumentException("CornerConfig name must not be blank");
      }
      if (!Double.isFinite(encoderOffsetRot)) {
        throw new IllegalArgumentException("CornerConfig encoderOffsetRot must be finite");
      }
      if (moduleTranslation == null
          || !Double.isFinite(moduleTranslation.getX())
          || !Double.isFinite(moduleTranslation.getY())) {
        throw new IllegalArgumentException("CornerConfig moduleTranslation must be finite");
      }
    }

    public CornerConfig(
        String name,
        int driveMotorId,
        int turnMotorId,
        int cancoderId,
        double encoderOffsetRot,
        Translation2d moduleTranslation) {
      this(
          name,
          driveMotorId,
          turnMotorId,
          cancoderId,
          encoderOffsetRot,
          name.endsWith("R") || moduleTranslation.getY() < 0.0,
          false,
          moduleTranslation);
    }
  }

  /** Reads {@code controllerProfile} from {@link FluxFig} {@code parameters.csv}. */
  public static String resolveControllerProfile(FluxFig fig) {
    if (fig != null && fig.hasParameter("controllerProfile")) {
      String profile = fig.getString("controllerProfile");
      if (profile != null && !profile.isBlank()) {
        return profile.trim();
      }
    }
    return "ROBORIO_CANIVORE_2026";
  }

  /**
   * Builds a complete 4-corner {@link SwerveConfig} for the given robot profile from {@link
   * FluxFig}.
   */
  public static SwerveConfig fromFluxFig(FluxFig fig, String profileRobot) {
    String prevProfile = fig.getActiveProfile();
    fig.setActiveProfile(profileRobot);
    try {
      String controllerProfile = resolveControllerProfile(fig);
      String canBus = fig.getString("swerveCanBus");
      double maxLin = fig.getDouble("maxLinearSpeedMps");
      double maxAng = fig.getDouble("maxAngularSpeedRadPerSec");
      double statorLimit = fig.getDouble("driveStatorLimitAmps");
      double supplyLimit = fig.getDouble("driveSupplyLimitAmps");
      double slipLimit = fig.getDouble("driveSlipCurrentAmps");
      int pigeonId = fig.getInt("pigeonId");
      double trackWidthM = fig.getDouble("trackWidthMeters");
      double wheelBaseM = fig.getDouble("wheelBaseMeters");
      double wheelRadiusM = fig.getDouble("wheelRadiusMeters");
      double driveGearRatio = fig.getDouble("driveGearRatio");
      double turnGearRatio = fig.getDouble("turnGearRatio");
      double couplingRatio =
          fig.hasParameter("swerveCouplingRatio")
              ? fig.getDouble("swerveCouplingRatio")
              : DEFAULT_COUPLING_RATIO;
      double configuredOdomHz =
          fig.hasParameter("odometryFrequencyHz") ? fig.getDouble("odometryFrequencyHz") : 0.0;
      double odomFreqHz =
          "SYSTEMCORE_2027".equalsIgnoreCase(controllerProfile) && configuredOdomHz <= 0.0
              ? PhoenixOdometryThread.resolveFrequencyHz(canBus, 0.0)
              : PhoenixOdometryThread.resolveFrequencyHz(canBus, configuredOdomHz);

      MechanismSpec flSpec = fig.getMechanismSpec(profileRobot, "SwerveDriveFL");
      if (statorLimit > 60.0
          || slipLimit > 60.0
          || flSpec.statorLimitAmps() > 60.0
          || flSpec.slipCurrentAmps() > 60.0) {
        throw new IllegalArgumentException(
            "Swerve stator/slip current limit must be <= 60.0A to prevent brownouts");
      }
      if (supplyLimit > 40.0 || flSpec.supplyLimitAmps() > 40.0) {
        throw new IllegalArgumentException(
            "Swerve drive supply current limit must be <= 40.0A to prevent breaker trips");
      }

      double halfX = wheelBaseM * 0.5;
      double halfY = trackWidthM * 0.5;
      CornerConfig[] corners = loadCornersFromTable(fig, profileRobot, halfX, halfY);

      return new SwerveConfig(
          canBus,
          pigeonId,
          trackWidthM,
          wheelBaseM,
          wheelRadiusM,
          driveGearRatio,
          turnGearRatio,
          maxLin,
          maxAng,
          Math.min(statorLimit, flSpec.statorLimitAmps()),
          Math.min(supplyLimit, flSpec.supplyLimitAmps()),
          Math.min(slipLimit, flSpec.slipCurrentAmps()),
          40.0,
          30.0,
          flSpec.kP(),
          flSpec.kI(),
          flSpec.kD(),
          flSpec.kS(),
          flSpec.kV(),
          flSpec.kA(),
          15.0,
          0.9,
          corners,
          odomFreqHz,
          couplingRatio,
          DEFAULT_ROBOT_MASS_KG,
          DEFAULT_ROBOT_MOI_KGM2,
          DEFAULT_WHEEL_COF);
    } finally {
      fig.setActiveProfile(prevProfile);
    }
  }

  private static CornerConfig[] loadCornersFromTable(
      FluxFig fig, String profileRobot, double halfX, double halfY) {
    String baseRobot =
        profileRobot.contains(":")
            ? profileRobot.substring(0, profileRobot.indexOf(':'))
            : profileRobot;
    List<Map<String, String>> rows = fig.getTable("swerve_modules");
    String[] expectedNames = {"FL", "FR", "BL", "BR"};
    Translation2d[] translations = {
      new Translation2d(halfX, halfY),
      new Translation2d(halfX, -halfY),
      new Translation2d(-halfX, halfY),
      new Translation2d(-halfX, -halfY)
    };
    CornerConfig[] corners = new CornerConfig[4];
    for (int i = 0; i < 4; i++) {
      String cornerName = expectedNames[i];
      Map<String, String> match = findCornerRow(rows, baseRobot, cornerName);
      if (match == null) {
        throw new IllegalArgumentException(
            "Missing swerve_modules.csv row for robot=" + baseRobot + ", corner=" + cornerName);
      }
      double offsetRot =
          Double.parseDouble(requireCell(match, "encoderOffsetRot", baseRobot, cornerName));
      if (!Double.isFinite(offsetRot) || offsetRot < -1.0 || offsetRot > 1.0) {
        throw new IllegalArgumentException(
            "Invalid swerve_modules.csv encoderOffsetRot for robot="
                + baseRobot
                + ", corner="
                + cornerName
                + ": "
                + offsetRot
                + " (expected finite value in [-1.0, 1.0])");
      }
      corners[i] =
          new CornerConfig(
              cornerName,
              Integer.parseInt(requireCell(match, "driveMotorId", baseRobot, cornerName)),
              Integer.parseInt(requireCell(match, "turnMotorId", baseRobot, cornerName)),
              Integer.parseInt(requireCell(match, "cancoderId", baseRobot, cornerName)),
              offsetRot,
              parseStrictBoolean(
                  requireCell(match, "invertDrive", baseRobot, cornerName),
                  "invertDrive",
                  baseRobot,
                  cornerName),
              parseStrictBoolean(
                  requireCell(match, "invertTurn", baseRobot, cornerName),
                  "invertTurn",
                  baseRobot,
                  cornerName),
              translations[i]);
    }
    return corners;
  }

  private static String requireCell(
      Map<String, String> row, String column, String robot, String corner) {
    String raw = row.get(column);
    if (raw == null || raw.isBlank()) {
      throw new IllegalArgumentException(
          "Blank swerve_modules.csv column '"
              + column
              + "' for robot="
              + robot
              + ", corner="
              + corner);
    }
    return raw.trim();
  }

  private static boolean parseStrictBoolean(
      String raw, String column, String robot, String corner) {
    if ("true".equalsIgnoreCase(raw)) {
      return true;
    }
    if ("false".equalsIgnoreCase(raw)) {
      return false;
    }
    throw new IllegalArgumentException(
        "Invalid boolean swerve_modules.csv column '"
            + column
            + "' for robot="
            + robot
            + ", corner="
            + corner
            + ": '"
            + raw
            + "' (expected true or false)");
  }

  private static Map<String, String> findCornerRow(
      List<Map<String, String>> rows, String robot, String cornerName) {
    for (Map<String, String> row : rows) {
      if (robot.equalsIgnoreCase(row.getOrDefault("robot", "").trim())
          && cornerName.equalsIgnoreCase(row.getOrDefault("corner", "").trim())) {
        return row;
      }
    }
    return null;
  }
}
