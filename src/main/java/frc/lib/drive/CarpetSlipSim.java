package frc.lib.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Pure-Java 2D FRC carpet tire-traction physics adapter (zero external vendordeps) modeling finite
 * tire coefficient of friction ({@code COF = 0.90-1.05}), longitudinal/lateral normal-force weight
 * transfer across all 4 swerve corners during acceleration and cornering, and coupled
 * linear/rotational slip-ratio traction clamping for {@code Mode.SIM}.
 */
public class CarpetSlipSim {
  public static final double GRAVITY_MPS2 = 9.80665;
  public static final double MIN_CARPET_COF = 0.90;
  public static final double MAX_CARPET_COF = 1.05;
  public static final double DEFAULT_CARPET_COF = 1.00;
  public static final double DEFAULT_CG_HEIGHT_METERS = 0.32;
  private static final double KINETIC_FRICTION_RATIO = 0.95;

  private final double robotMassKg;
  private final double robotMoiKgM2;
  private final double cgHeightMeters;
  private final double wheelBaseMeters;
  private final double trackWidthMeters;
  private final double cornerRadiusMeters;
  private final double tireCof;

  private final double[] cornerNormalForcesN = new double[4];
  private final ChassisSpeeds achievedSpeeds = new ChassisSpeeds();
  private double lastSlipRatio = 0.0;

  public CarpetSlipSim(SwerveConfig config) {
    this(
        config.robotMassKg(),
        config.robotMoiKgM2(),
        DEFAULT_CG_HEIGHT_METERS,
        config.wheelBaseMeters(),
        config.trackWidthMeters(),
        MathUtil.clamp(config.wheelCof(), MIN_CARPET_COF, MAX_CARPET_COF));
  }

  /** Creates a {@link CarpetSlipSim} from {@link SwerveConfig} with an explicit carpet COF. */
  public static CarpetSlipSim fromSwerveConfig(SwerveConfig config, double tireCof) {
    if (config == null) {
      throw new IllegalArgumentException("CarpetSlipSim SwerveConfig must not be null");
    }
    return new CarpetSlipSim(
        config.robotMassKg(),
        config.robotMoiKgM2(),
        DEFAULT_CG_HEIGHT_METERS,
        config.wheelBaseMeters(),
        config.trackWidthMeters(),
        tireCof);
  }

  public CarpetSlipSim(
      double robotMassKg,
      double robotMoiKgM2,
      double cgHeightMeters,
      double wheelBaseMeters,
      double trackWidthMeters,
      double tireCof) {
    if (!Double.isFinite(robotMassKg) || robotMassKg <= 0.0) {
      throw new IllegalArgumentException("robotMassKg must be finite and > 0");
    }
    if (!Double.isFinite(robotMoiKgM2) || robotMoiKgM2 <= 0.0) {
      throw new IllegalArgumentException("robotMoiKgM2 must be finite and > 0");
    }
    if (!Double.isFinite(cgHeightMeters) || cgHeightMeters < 0.0) {
      throw new IllegalArgumentException("cgHeightMeters must be finite and >= 0");
    }
    if (!Double.isFinite(wheelBaseMeters)
        || wheelBaseMeters <= 0.0
        || !Double.isFinite(trackWidthMeters)
        || trackWidthMeters <= 0.0) {
      throw new IllegalArgumentException("wheelBaseMeters and trackWidthMeters must be > 0");
    }
    if (!Double.isFinite(tireCof) || tireCof < MIN_CARPET_COF || tireCof > MAX_CARPET_COF) {
      throw new IllegalArgumentException(
          "tireCof must lie in [" + MIN_CARPET_COF + ", " + MAX_CARPET_COF + "], got " + tireCof);
    }
    this.robotMassKg = robotMassKg;
    this.robotMoiKgM2 = robotMoiKgM2;
    this.cgHeightMeters = cgHeightMeters;
    this.wheelBaseMeters = wheelBaseMeters;
    this.trackWidthMeters = trackWidthMeters;
    this.cornerRadiusMeters = Math.hypot(wheelBaseMeters * 0.5, trackWidthMeters * 0.5);
    this.tireCof = tireCof;
    reset();
  }

  /** Resets integrated robot velocity, corner normal forces, and slip ratio to stationary rest. */
  public void reset() {
    achievedSpeeds.vxMetersPerSecond = 0.0;
    achievedSpeeds.vyMetersPerSecond = 0.0;
    achievedSpeeds.omegaRadiansPerSecond = 0.0;
    lastSlipRatio = 0.0;
    double staticPerCorner = (robotMassKg * GRAVITY_MPS2) * 0.25;
    for (int i = 0; i < 4; i++) {
      cornerNormalForcesN[i] = staticPerCorner;
    }
  }

  /**
   * Advances the 2D carpet-traction model by {@code dtSec}, clamping requested robot-relative
   * acceleration against per-corner weight-transferred tire friction limits.
   *
   * <p>Reuses an internal {@link ChassisSpeeds} instance for zero per-loop allocations.
   */
  public ChassisSpeeds applyTraction(ChassisSpeeds commandedRobotSpeeds, double dtSec) {
    if (commandedRobotSpeeds == null
        || !Double.isFinite(commandedRobotSpeeds.vxMetersPerSecond)
        || !Double.isFinite(commandedRobotSpeeds.vyMetersPerSecond)
        || !Double.isFinite(commandedRobotSpeeds.omegaRadiansPerSecond)) {
      reset();
      return achievedSpeeds;
    }
    double dt = (Double.isFinite(dtSec) && dtSec > 1e-4) ? dtSec : 0.020;

    // Rotate previous robot-relative velocity into the new body frame (exact 2D rigid-body
    // kinematics: a_body = dv_body/dt + omega x v_body) so spinning while translating does not
    // create phantom tire slip.
    double dTheta = achievedSpeeds.omegaRadiansPerSecond * dt;
    double cosDt = Math.cos(dTheta);
    double sinDt = Math.sin(dTheta);
    double prevVxRot =
        achievedSpeeds.vxMetersPerSecond * cosDt + achievedSpeeds.vyMetersPerSecond * sinDt;
    double prevVyRot =
        -achievedSpeeds.vxMetersPerSecond * sinDt + achievedSpeeds.vyMetersPerSecond * cosDt;

    double reqAx = (commandedRobotSpeeds.vxMetersPerSecond - prevVxRot) / dt;
    double reqAy = (commandedRobotSpeeds.vyMetersPerSecond - prevVyRot) / dt;
    double reqAlpha =
        (commandedRobotSpeeds.omegaRadiansPerSecond - achievedSpeeds.omegaRadiansPerSecond) / dt;

    // Quasi-static longitudinal and lateral normal-force weight transfer across [FL, FR, BL, BR],
    // strictly conserving total vertical reaction force sum(N_i) == robotMassKg * GRAVITY_MPS2.
    double totalWeightN = robotMassKg * GRAVITY_MPS2;
    double staticN = totalWeightN * 0.25;
    double dNx =
        MathUtil.clamp(
            (robotMassKg * reqAx * cgHeightMeters) / (2.0 * wheelBaseMeters), -staticN, staticN);
    double dNy =
        MathUtil.clamp(
            (robotMassKg * reqAy * cgHeightMeters) / (2.0 * trackWidthMeters), -staticN, staticN);
    cornerNormalForcesN[0] = Math.max(0.0, staticN - dNx - dNy);
    cornerNormalForcesN[1] = Math.max(0.0, staticN - dNx + dNy);
    cornerNormalForcesN[2] = Math.max(0.0, staticN + dNx - dNy);
    cornerNormalForcesN[3] = Math.max(0.0, staticN + dNx + dNy);
    double sumN =
        cornerNormalForcesN[0]
            + cornerNormalForcesN[1]
            + cornerNormalForcesN[2]
            + cornerNormalForcesN[3];
    if (sumN > 1e-6) {
      double normScale = totalWeightN / sumN;
      for (int i = 0; i < 4; i++) {
        cornerNormalForcesN[i] *= normScale;
      }
    }

    double reqLinearAccel = Math.hypot(reqAx, reqAy);
    double reqForcePerWheel = (robotMassKg * reqLinearAccel) * 0.25;
    double reqRotForcePerWheel = (robotMoiKgM2 * Math.abs(reqAlpha)) / (4.0 * cornerRadiusMeters);
    double totalReqWheelForce = reqForcePerWheel + reqRotForcePerWheel;
    double demandTotalForce = 4.0 * totalReqWheelForce;

    // Sum per-corner friction envelopes (allowing loaded axles to carry torque up to their tire
    // circle) while tracking individual-wheel slip and applying kinetic friction reduction when
    // total chassis demand saturates the tire patch.
    double maxStaticTotalForce = 0.0;
    boolean anyWheelSlipping = false;
    for (int i = 0; i < 4; i++) {
      double wheelMaxForce = tireCof * cornerNormalForcesN[i];
      maxStaticTotalForce += wheelMaxForce;
      if (totalReqWheelForce > wheelMaxForce) {
        anyWheelSlipping = true;
      }
    }

    double tractionScale = 1.0;
    if (demandTotalForce > maxStaticTotalForce && demandTotalForce > 1e-6) {
      double deliverableTotalForce = maxStaticTotalForce * KINETIC_FRICTION_RATIO;
      tractionScale = MathUtil.clamp(deliverableTotalForce / demandTotalForce, 0.0, 1.0);
      lastSlipRatio = MathUtil.clamp(1.0 - tractionScale, 0.0, 1.0);
    } else if (anyWheelSlipping && demandTotalForce > 1e-6) {
      // Partial unloaded-axle slip: slight traction dip while loaded wheels absorb torque.
      tractionScale = 0.96;
      lastSlipRatio = 0.04;
    } else {
      lastSlipRatio = 0.0;
    }

    achievedSpeeds.vxMetersPerSecond = prevVxRot + reqAx * tractionScale * dt;
    achievedSpeeds.vyMetersPerSecond = prevVyRot + reqAy * tractionScale * dt;
    achievedSpeeds.omegaRadiansPerSecond += reqAlpha * tractionScale * dt;
    return achievedSpeeds;
  }

  public double getLastSlipRatio() {
    return lastSlipRatio;
  }

  /** Returns the latest normal force (Newtons) on corner {@code 0=FL, 1=FR, 2=BL, 3=BR}. */
  public double getCornerNormalForceN(int cornerIndex) {
    if (cornerIndex < 0 || cornerIndex >= 4) {
      throw new IllegalArgumentException("cornerIndex must be in [0, 3], got " + cornerIndex);
    }
    return cornerNormalForcesN[cornerIndex];
  }

  public double getTireCof() {
    return tireCof;
  }

  public double getRobotMassKg() {
    return robotMassKg;
  }

  public double getRobotMoiKgM2() {
    return robotMoiKgM2;
  }
}
