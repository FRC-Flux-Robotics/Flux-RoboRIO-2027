package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.ModuleIO;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxFig;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class OdometryRecoveryTest {
  private static final double EPS = 1e-9;
  private static SwerveConfig config;

  private static final class Wheel implements ModuleIO {
    boolean driveConnected = true;
    boolean turnConnected = true;
    double time;
    double[] meters = {4.0};
    Rotation2d[] angles = {Rotation2d.kZero};

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      inputs.driveConnected = driveConnected;
      inputs.turnConnected = turnConnected;
      inputs.odometryTimestamps = new double[meters.length];
      inputs.odometryDrivePositionsRad = new double[meters.length];
      inputs.odometryTurnPositions = angles;
      for (int i = 0; i < meters.length; i++) {
        time += 0.004;
        inputs.odometryTimestamps[i] = time;
        inputs.odometryDrivePositionsRad[i] = meters[i] / config.wheelRadiusMeters();
        inputs.drivePositionRad = inputs.odometryDrivePositionsRad[i];
      }
    }
  }

  private static final class Gyro implements GyroIO {
    boolean connected = true;
    Rotation2d[] yaw = {Rotation2d.kZero};

    @Override
    public void updateInputs(GyroIOInputs inputs) {
      inputs.connected = connected;
      inputs.odometryYawPositions = yaw;
      inputs.yawPosition = yaw[yaw.length - 1];
    }
  }

  private final Wheel[] wheels = {new Wheel(), new Wheel(), new Wheel(), new Wheel()};
  private final Gyro gyro = new Gyro();
  private final Drive drive = new Drive(config, gyro, wheels);

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize(500, 0));
    config =
        SwerveConfig.fromFluxFig(
            FluxFig.load(Path.of("src/main/deploy/configs"), "CHASSIS_3"), "CHASSIS_3");
  }

  @AfterEach
  void cleanup() {
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, 90.0})
  void fieldForwardStaysRobotRightWhenGyroReturns(double recoveredDegrees) {
    gyro.yaw[0] = Rotation2d.fromDegrees(90);
    drive.periodic();
    drive.setPose(new Pose2d(3, 3, gyro.yaw[0]));
    gyro.connected = false;
    drive.periodic();
    gyro.connected = true;
    gyro.yaw[0] = Rotation2d.fromDegrees(recoveredDegrees);
    drive.periodic();
    drive.runFieldRelative(new ChassisSpeeds(1, 0, 0), true, 0);
    assertEquals(0, drive.getLastCommandedSpeeds().vxMetersPerSecond, EPS);
    assertEquals(-1, drive.getLastCommandedSpeeds().vyMetersPerSecond, EPS);
    gyro.yaw[0] = Rotation2d.fromDegrees(recoveredDegrees + 2);
    drive.periodic();
    assertEquals(92, drive.getRotation().getDegrees(), EPS);
    assertEquals(92, Math.toDegrees(drive.getUnwrappedGyroYawRad()), EPS);
  }

  @Test
  void slowerConnectedGyroStillCorrectsWheelSlip() {
    drive.periodic();
    for (int i = 0; i < wheels.length; i++) {
      var corner = config.corners()[i].moduleTranslation();
      double step = corner.getNorm() * Math.toRadians(1);
      wheels[i].meters = new double[] {4 + step, 4 + 2 * step, 4 + 3 * step};
      wheels[i].angles = new Rotation2d[3];
      Arrays.fill(wheels[i].angles, corner.getAngle().plus(Rotation2d.fromDegrees(90)));
    }
    // One valid yaw at the end of three wheel samples, not a reset or lost sensor.
    drive.periodic();
    assertEquals(0, drive.getRotation().getDegrees(), EPS);
    assertEquals(0, drive.getUnwrappedGyroYawRad(), EPS);
  }

  @Test
  void wheelTwistBridgesMissingAndFirstRecoveredYawWithinOneBatch() {
    gyro.yaw[0] = Rotation2d.fromDegrees(179);
    drive.periodic();
    for (int i = 0; i < wheels.length; i++) {
      var corner = config.corners()[i].moduleTranslation();
      double step = corner.getNorm() * Math.toRadians(1);
      wheels[i].meters = new double[] {4 + step, 4 + 2 * step, 4 + 2 * step};
      wheels[i].angles = new Rotation2d[3];
      Arrays.fill(wheels[i].angles, corner.getAngle().plus(Rotation2d.fromDegrees(90)));
    }
    gyro.yaw =
        new Rotation2d[] {new Rotation2d(Double.NaN), Rotation2d.kZero, Rotation2d.fromDegrees(2)};
    drive.periodic();
    assertEquals(-177, drive.getRotation().getDegrees(), EPS);
    assertEquals(183, Math.toDegrees(drive.getUnwrappedGyroYawRad()), EPS);
  }

  @ParameterizedTest
  @ValueSource(booleans = {true, false})
  void ignoreDisconnectedWheelAndRebaseAtNewEncoderOrigin(boolean driveFault) {
    drive.periodic();
    drive.setPose(new Pose2d(4, 3, Rotation2d.kZero));
    Wheel rearRight = wheels[3];
    rearRight.driveConnected = !driveFault;
    rearRight.turnConnected = driveFault;
    rearRight.meters[0] = 0;
    drive.periodic();
    assertEquals(4, drive.getPose().getX(), EPS);
    rearRight.driveConnected = rearRight.turnConnected = true;
    rearRight.meters[0] = 1;
    drive.periodic();
    assertEquals(4, drive.getPose().getX(), EPS);
    for (Wheel wheel : wheels) {
      wheel.meters[0] += 0.01;
    }
    drive.periodic();
    assertEquals(4.01, drive.getPose().getX(), EPS);
  }

  @ParameterizedTest
  @ValueSource(booleans = {true, false})
  void rejectOnlyBadIntervalWithinBatchAndResumeFromFreshBaseline(boolean badDistance) {
    drive.periodic();
    drive.setPose(new Pose2d(4, 3, Rotation2d.kZero));
    gyro.yaw = new Rotation2d[4];
    Arrays.fill(gyro.yaw, Rotation2d.kZero);
    for (Wheel wheel : wheels) {
      wheel.meters = new double[] {4.01, 4.02, 4.03, 4.04};
      wheel.angles = new Rotation2d[4];
      Arrays.fill(wheel.angles, Rotation2d.kZero);
    }
    wheels[2].meters = new double[] {4.01, badDistance ? Double.NaN : 0, 0, 0.01};
    if (!badDistance) {
      wheels[2].angles[1] = new Rotation2d(Double.POSITIVE_INFINITY);
    }
    drive.periodic();
    assertEquals(4.02, drive.getPose().getX(), EPS);
    assertEquals(3, drive.getPose().getY(), EPS);
  }

  @Test
  void poseResetDuringDropoutDoesNotSeedEstimatorWithInvalidWheel() {
    drive.periodic();
    wheels[1].meters[0] = Double.NaN;
    drive.periodic();
    drive.setPose(new Pose2d(2, 3, Rotation2d.kZero));
    wheels[1].meters[0] = 0;
    drive.periodic();
    assertEquals(2, drive.getPose().getX(), EPS);
    assertEquals(3, drive.getPose().getY(), EPS);
  }
}
