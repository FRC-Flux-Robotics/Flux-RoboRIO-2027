package frc.lib.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.drive.Drive;
import frc.lib.drive.VirtualGeofence;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions.FieldProfile;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Automated 4-Capsule High-Intensity Shop Floor Torture Suite ({@code ShopStressSuiteCmd}) executed
 * inside the active shop micro-arena bounds ({@link FieldFrame}) under {@link VirtualGeofence}
 * protection without mutating global static {@code FieldPositions} state:
 *
 * <ol>
 *   <li>{@code SUICIDE_SHUTTLE}: Hard X-axis launch &amp; snap reversal inside arena bounds.
 *   <li>{@code BEYBLADE_FIGURE_8}: Simultaneous translation + {@code 540 deg/s} spin.
 *   <li>{@code VIRTUAL_TARGET_TRACK}: Perimeter strafe while tracking a virtual target.
 *   <li>{@code BOX_STEP_90_DEG}: Sharp 90-degree cornering holding each leg across {@code
 *       LOOPS_PER_CAPSULE / 4} consecutive loops.
 * </ol>
 */
public class ShopStressSuiteCmd extends Command {
  public static final int LOOPS_PER_CAPSULE = 20;
  public static final int TOTAL_LOOPS = LOOPS_PER_CAPSULE * 4;
  private static final int BOX_LEG_LOOPS = Math.max(1, LOOPS_PER_CAPSULE / 4);
  private static final double WALL_BREACH_TOLERANCE_METERS = 0.05;

  public enum Capsule {
    SUICIDE_SHUTTLE,
    BEYBLADE_FIGURE_8,
    VIRTUAL_TARGET_TRACK,
    BOX_STEP_90_DEG
  }

  private static final Capsule[] CAPSULES = Capsule.values();

  private final Drive drive;
  private final BooleanSupplier deadManHeldSupplier;
  private final Supplier<FieldFrame> fieldFrameSupplier;
  private final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();

  private int loopCount = 0;
  private int wallBreachCount = 0;
  private Capsule activeCapsule = Capsule.SUICIDE_SHUTTLE;

  public ShopStressSuiteCmd(Drive drive, BooleanSupplier deadManHeldSupplier) {
    this(drive, deadManHeldSupplier, drive::getFieldFrame);
  }

  public ShopStressSuiteCmd(
      Drive drive, BooleanSupplier deadManHeldSupplier, Supplier<FieldFrame> fieldFrameSupplier) {
    this.drive = drive;
    this.deadManHeldSupplier = (deadManHeldSupplier != null) ? deadManHeldSupplier : () -> false;
    this.fieldFrameSupplier =
        (fieldFrameSupplier != null) ? fieldFrameSupplier : drive::getFieldFrame;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    loopCount = 0;
    wallBreachCount = 0;
    activeCapsule = Capsule.SUICIDE_SHUTTLE;
    Logger.recordOutput("ShopStressSuite/Completed", false);
    Logger.recordOutput("ShopStressSuite/WallBreaches", 0);
  }

  @Override
  public void execute() {
    if (!deadManHeldSupplier.getAsBoolean()) {
      drive.stopWithX();
      return;
    }

    loopCount++;
    int capsuleIdx = Math.min(CAPSULES.length - 1, (loopCount - 1) / LOOPS_PER_CAPSULE);
    activeCapsule = CAPSULES[capsuleIdx];
    int capsuleLocalLoop = (loopCount - 1) % LOOPS_PER_CAPSULE;

    switch (activeCapsule) {
      case SUICIDE_SHUTTLE -> {
        scratchFieldSpeeds.vxMetersPerSecond = (capsuleLocalLoop % 10 < 5) ? 3.2 : -3.2;
        scratchFieldSpeeds.vyMetersPerSecond = 0.0;
        scratchFieldSpeeds.omegaRadiansPerSecond = 0.0;
      }
      case BEYBLADE_FIGURE_8 -> {
        scratchFieldSpeeds.vxMetersPerSecond = 1.5 * Math.cos(loopCount * 0.3);
        scratchFieldSpeeds.vyMetersPerSecond = 0.6 * Math.sin(loopCount * 0.6);
        scratchFieldSpeeds.omegaRadiansPerSecond = Math.toRadians(540.0);
      }
      case VIRTUAL_TARGET_TRACK -> {
        scratchFieldSpeeds.vxMetersPerSecond = 0.0;
        scratchFieldSpeeds.vyMetersPerSecond = (capsuleLocalLoop % 10 < 5) ? 1.8 : -1.8;
        scratchFieldSpeeds.omegaRadiansPerSecond = 2.2;
      }
      case BOX_STEP_90_DEG -> {
        int leg = Math.min(3, capsuleLocalLoop / BOX_LEG_LOOPS);
        if (leg == 0) {
          scratchFieldSpeeds.vxMetersPerSecond = 2.2;
          scratchFieldSpeeds.vyMetersPerSecond = 0.0;
        } else if (leg == 1) {
          scratchFieldSpeeds.vxMetersPerSecond = 0.0;
          scratchFieldSpeeds.vyMetersPerSecond = 1.4;
        } else if (leg == 2) {
          scratchFieldSpeeds.vxMetersPerSecond = -2.2;
          scratchFieldSpeeds.vyMetersPerSecond = 0.0;
        } else {
          scratchFieldSpeeds.vxMetersPerSecond = 0.0;
          scratchFieldSpeeds.vyMetersPerSecond = -1.4;
        }
        scratchFieldSpeeds.omegaRadiansPerSecond = 0.0;
      }
    }

    Pose2d pose = drive.getPose();
    FieldFrame shopFrame = fieldFrameSupplier.get().withFieldProfile(FieldProfile.SHOP_5X3);
    ChassisSpeeds clampedField =
        VirtualGeofence.clampFieldSpeeds(
            pose.getX(),
            pose.getY(),
            scratchFieldSpeeds,
            true,
            drive.getLastVisionSightAgeSec(),
            shopFrame);
    drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(clampedField, pose.getRotation()));

    Pose2d afterPose = drive.getPose();
    double safeMinX = shopFrame.shopMinX() + VirtualGeofence.TOTAL_CLEARANCE_METERS;
    double safeMaxX = shopFrame.shopMaxX() - VirtualGeofence.TOTAL_CLEARANCE_METERS;
    double safeMinY = shopFrame.shopMinY() + VirtualGeofence.TOTAL_CLEARANCE_METERS;
    double safeMaxY = shopFrame.shopMaxY() - VirtualGeofence.TOTAL_CLEARANCE_METERS;
    if (afterPose.getX() < safeMinX - WALL_BREACH_TOLERANCE_METERS
        || afterPose.getX() > safeMaxX + WALL_BREACH_TOLERANCE_METERS
        || afterPose.getY() < safeMinY - WALL_BREACH_TOLERANCE_METERS
        || afterPose.getY() > safeMaxY + WALL_BREACH_TOLERANCE_METERS) {
      wallBreachCount++;
    }

    Logger.recordOutput("ShopStressSuite/ActiveCapsule", activeCapsule.name());
    Logger.recordOutput("ShopStressSuite/WallBreaches", wallBreachCount);
  }

  @Override
  public boolean isFinished() {
    return loopCount >= TOTAL_LOOPS;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stopOutputs();
    Logger.recordOutput("ShopStressSuite/Completed", !interrupted && loopCount >= TOTAL_LOOPS);
  }

  public int getWallBreachCount() {
    return wallBreachCount;
  }

  public Capsule getActiveCapsule() {
    return activeCapsule;
  }
}
