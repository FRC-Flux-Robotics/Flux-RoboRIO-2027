package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.drive.Drive;
import frc.lib.util.FieldPositions;
import frc.robot.RobotContainer;
import frc.robot.Superstructure;
import frc.robot.util.ShotCalculator;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 2026 {@code FUEL}-only automated range-table calibration command ({@code ShotCalibrationCmd}).
 *
 * <p>Steps through 5 calibration setpoints, commands the {@link Superstructure} to {@code
 * PREPPING_SHOT} (never feeding the hopper), samples actual measured hub distance, shooter
 * velocity, and hood position, and records {@link Locale#ROOT}-formatted {@code (distanceMeters,
 * shooterRps, hoodRotations, timeOfFlightSeconds)} rows to {@code ShotCalibration/*} so {@code
 * FluxProcessor --calibrate-sim} or {@code FluxFig} can promote them into {@code range_table.csv}.
 */
public class ShotCalibrationCmd extends Command {
  public static final double[] CALIBRATION_DISTANCES_METERS = {1.22, 1.93, 2.84, 3.76, 4.67};
  public static final int LOOPS_PER_DISTANCE_STEP = 12;

  private final Drive drive;
  private final Superstructure superstructure;
  private final ShotCalculator shotCalculator;
  private final Supplier<Translation2d> targetSupplier;

  private final List<String> recordedCsvRows = new ArrayList<>();
  private int loopCount = 0;

  public ShotCalibrationCmd(
      Drive drive,
      Superstructure superstructure,
      ShotCalculator shotCalculator,
      Supplier<Translation2d> targetSupplier) {
    this.drive = drive;
    this.superstructure = superstructure;
    this.shotCalculator = shotCalculator;
    this.targetSupplier = targetSupplier;
    addRequirements(superstructure);
  }

  @Override
  public void initialize() {
    loopCount = 0;
    recordedCsvRows.clear();
    Logger.recordOutput("ShotCalibration/Completed", false);
    Logger.recordOutput("ShotCalibration/RecordedPoints", 0);
  }

  @Override
  public void execute() {
    loopCount++;
    int stepIdx =
        Math.min(
            CALIBRATION_DISTANCES_METERS.length - 1, (loopCount - 1) / LOOPS_PER_DISTANCE_STEP);
    double testDist = CALIBRATION_DISTANCES_METERS[stepIdx];

    Pose2d robotPose = drive.getPose();
    Translation2d hubTarget =
        (targetSupplier != null && targetSupplier.get() != null)
            ? targetSupplier.get()
            : FieldPositions.forAlliance(RobotContainer.HUB_TARGET_METERS);
    double actualHubDistanceMeters = robotPose.getTranslation().getDistance(hubTarget);

    ChassisSpeeds fieldSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(drive.getChassisSpeeds(), robotPose.getRotation());
    ShotSolution sol =
        shotCalculator.calculate(
            robotPose,
            fieldSpeeds,
            robotPose.getTranslation().plus(new Translation2d(testDist, 0.0)));
    double headingErrRad =
        Math.abs(
            MathUtil.angleModulus(
                sol.driveAimHeading().minus(robotPose.getRotation()).getRadians()));
    superstructure.applyShotSolution(
        sol, false, headingErrRad, shotCalculator.isInRange(sol.effectiveDistanceMeters()));

    double measuredShooterRps = superstructure.getShooter().getVelocity();
    double measuredHoodRot = superstructure.getHood().getPosition();
    if (loopCount % LOOPS_PER_DISTANCE_STEP == 0) {
      double safeDist = Double.isFinite(actualHubDistanceMeters) ? actualHubDistanceMeters : 0.0;
      double safeRps = Double.isFinite(measuredShooterRps) ? measuredShooterRps : 0.0;
      double safeHood = Double.isFinite(measuredHoodRot) ? measuredHoodRot : 0.0;
      double safeTof = Double.isFinite(sol.timeOfFlightSeconds()) ? sol.timeOfFlightSeconds() : 0.0;
      String row =
          String.format(Locale.ROOT, "%.2f,%.2f,%.2f,%.3f", safeDist, safeRps, safeHood, safeTof);
      recordedCsvRows.add(row);
      Logger.recordOutput("ShotCalibration/LatestRow", row);
      Logger.recordOutput("ShotCalibration/RecordedPoints", recordedCsvRows.size());
    }
    Logger.recordOutput("ShotCalibration/TargetHubMeters", hubTarget);
    Logger.recordOutput("ShotCalibration/ActualHubDistanceMeters", actualHubDistanceMeters);
    Logger.recordOutput("ShotCalibration/MeasuredShooterRps", measuredShooterRps);
    Logger.recordOutput("ShotCalibration/MeasuredHoodRot", measuredHoodRot);
  }

  @Override
  public boolean isFinished() {
    return loopCount >= CALIBRATION_DISTANCES_METERS.length * LOOPS_PER_DISTANCE_STEP;
  }

  @Override
  public void end(boolean interrupted) {
    superstructure.requestState(Superstructure.State.IDLE);
    Logger.recordOutput("ShotCalibration/Completed", !interrupted && isFinished());
  }

  public List<String> getRecordedCsvRows() {
    return Collections.unmodifiableList(recordedCsvRows);
  }
}
