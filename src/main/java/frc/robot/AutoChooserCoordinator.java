package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.commands.DriveCommands;
import frc.lib.commands.DriveToPose;
import frc.lib.commands.PitSystemCheckCmd;
import frc.lib.drive.Drive;
import frc.robot.RobotIoFactory.WiredHardware;
import frc.robot.Superstructure.State;
import frc.robot.autos.StudentAutoRoutines;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.Locale;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Registers PathPlanner {@link NamedCommands} (including {@code "stow"}, {@code "scoreHigh"},
 * {@code "feed"}, {@code "setShortRange"}, and pit-gated {@code "homeHood"}) and populates {@code
 * Auto/Chooser} with safe default, vision-gated match autos, and Test-mode-only pit/SysId routines.
 */
public final class AutoChooserCoordinator {

  private final WiredHardware hardware;
  private final LoggedDashboardChooser<Command> autoChooser;
  private final Set<Command> pitTestChooserCommands =
      Collections.newSetFromMap(new IdentityHashMap<>());

  public AutoChooserCoordinator(
      WiredHardware hardware,
      Supplier<ShotSolution> autoFeedSupplier,
      Supplier<Command> safeHoodHomingFactory,
      Supplier<PitSystemCheckCmd> pitSystemCheckFactory) {
    this.hardware = hardware;
    registerNamedCommands(autoFeedSupplier, safeHoodHomingFactory);
    this.autoChooser = new LoggedDashboardChooser<>("Auto/Chooser");
    configureAutoChooser(pitSystemCheckFactory);
  }

  private void registerNamedCommands(
      Supplier<ShotSolution> autoFeedSupplier, Supplier<Command> safeHoodHomingFactory) {
    Superstructure ss = hardware.superstructure();
    NamedCommands.registerCommand(
        "intake", Commands.runOnce(() -> ss.requestState(State.INTAKING), ss));
    NamedCommands.registerCommand(
        "startIntake", Commands.runOnce(() -> ss.requestState(State.INTAKING), ss));
    NamedCommands.registerCommand(
        "deployIntake", Commands.runOnce(() -> ss.requestState(State.INTAKING), ss));
    NamedCommands.registerCommand("idle", Commands.runOnce(() -> ss.requestState(State.IDLE), ss));
    NamedCommands.registerCommand(
        "stopIntake", Commands.runOnce(() -> ss.requestState(State.IDLE), ss));
    NamedCommands.registerCommand(
        "stowIntake", Commands.runOnce(() -> ss.requestState(State.IDLE), ss));
    NamedCommands.registerCommand(
        "stopAll", Commands.runOnce(() -> ss.requestState(State.IDLE), ss));
    NamedCommands.registerCommand("stow", Commands.runOnce(() -> ss.requestState(State.IDLE), ss));
    NamedCommands.registerCommand(
        "setShortRange",
        Commands.runOnce(
            () -> {
              ShotSolution shortPreset = hardware.shotCalculator().getShortRangePreset();
              ss.prepShot(shortPreset.shooterRps(), shortPreset.hoodRotations());
            },
            ss));
    NamedCommands.registerCommand("feed", Commands.runOnce(autoFeedSupplier::get, ss));
    NamedCommands.registerCommand("scoreHigh", Commands.runOnce(autoFeedSupplier::get, ss));
    NamedCommands.registerCommand(
        "outtake", Commands.runOnce(() -> ss.requestState(State.OUTTAKING), ss));
    NamedCommands.registerCommand(
        "homeHood", OperatorBindings.guardPitCommand(safeHoodHomingFactory.get()));
  }

  private void configureAutoChooser(Supplier<PitSystemCheckCmd> pitSystemCheckFactory) {
    Drive drive = hardware.drive();
    autoChooser.addDefaultOption(
        RobotContainer.SAFE_DEFAULT_AUTO_NAME, createSafeDefaultAutoCommand());
    if (hardware.cameraCount() > 0) {
      var namedAutos =
          StudentAutoRoutines.createNamedAutos(
              drive,
              hardware.superstructure(),
              hardware.shotCalculator(),
              hardware.preMatchCalibrator());
      for (var entry : namedAutos.entrySet()) {
        autoChooser.addOption(entry.getKey(), entry.getValue());
      }
      addStandalonePath("Hub to Depot PathPlanner Path", "Hub to Depot");
      autoChooser.addOption(
          "Hub DriveToPose (2.5m, 4.1m)",
          Commands.defer(
              () ->
                  new DriveToPose(
                      drive,
                      () -> drive.getFieldFrame().forAlliance(RobotContainer.BLUE_HUB_ALIGN_POSE),
                      () -> true),
              Set.of(drive)));
      addStandalonePath("Shop 5x3 Shuttle Path", "Shop_Center_Shuttle");
      addStandalonePath("Pre-Kickoff 2-Piece Template", "PreKickoff_2Piece_Template");
    } else {
      for (var entry : StudentAutoRoutines.createChassisBringupAutos(drive).entrySet()) {
        autoChooser.addOption(entry.getKey(), entry.getValue());
      }
    }

    PitSystemCheckCmd pitCheck = pitSystemCheckFactory.get();
    long pitSec = Math.max(1L, Math.round(pitCheck.getTotalLoops() * drive.getLoopPeriodSeconds()));
    addPitOption("Pit System Check (~" + pitSec + "s)", pitCheck);
    addPitOption(
        "Wheel Radius Characterization (Spin)", DriveCommands.wheelRadiusCharacterization(drive));
    addPitOption(
        "SysId Translation Quasistatic Fwd",
        DriveCommands.sysIdTranslationQuasistatic(drive, SysIdRoutine.Direction.kForward));
    addPitOption(
        "SysId Translation Quasistatic Rev",
        DriveCommands.sysIdTranslationQuasistatic(drive, SysIdRoutine.Direction.kReverse));
    addPitOption(
        "SysId Translation Dynamic Fwd",
        DriveCommands.sysIdTranslationDynamic(drive, SysIdRoutine.Direction.kForward));
    addPitOption(
        "SysId Translation Dynamic Rev",
        DriveCommands.sysIdTranslationDynamic(drive, SysIdRoutine.Direction.kReverse));
    addPitOption(
        "SysId Steer Quasistatic Fwd",
        DriveCommands.sysIdSteerQuasistatic(drive, SysIdRoutine.Direction.kForward));
    addPitOption(
        "SysId Steer Dynamic Fwd",
        DriveCommands.sysIdSteerDynamic(drive, SysIdRoutine.Direction.kForward));
    addPitOption(
        "SysId Rotation Quasistatic Fwd",
        DriveCommands.sysIdRotationQuasistatic(drive, SysIdRoutine.Direction.kForward));
    addPitOption(
        "SysId Rotation Dynamic Fwd",
        DriveCommands.sysIdRotationDynamic(drive, SysIdRoutine.Direction.kForward));
  }

  private void addStandalonePath(String name, String file) {
    // A one-shot intake marker can outlive the path if its stop marker is never reached.
    Command path =
        hardware
            .drive()
            .followPathCommand(file)
            .finallyDo(() -> {
              hardware.drive().stopOutputs();
              hardware.superstructure().requestState(State.IDLE);
            })
            .withName(name);
    autoChooser.addOption(name, path);
  }

  private Command createSafeDefaultAutoCommand() {
    Drive drive = hardware.drive();
    return Commands.runOnce(drive::stopOutputs, drive)
        .andThen(Commands.idle(drive))
        .withName(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
  }

  private void addPitOption(String name, Command command) {
    Command gated = OperatorBindings.guardPitCommand(command);
    pitTestChooserCommands.add(gated);
    autoChooser.addOption(name, gated);
  }

  public LoggedDashboardChooser<Command> getAutoChooser() {
    return autoChooser;
  }

  public Command getAutonomousCommand() {
    Command selected = autoChooser.get();
    return (selected != null) ? selected : createSafeDefaultAutoCommand();
  }

  public Command getSelectedPitTestCommand() {
    if (!RobotContainer.isPitTestAllowed()) {
      return null;
    }
    Command selected = autoChooser.get();
    return (selected != null && pitTestChooserCommands.contains(selected)) ? selected : null;
  }

  public Command resolveAutonomousCommand(String selector) {
    if (selector == null || selector.isBlank()) {
      return StudentAutoRoutines.createStudentDefaultAuto(
          hardware.drive(), hardware.superstructure(), hardware.shotCalculator());
    }
    String needle = selector.trim().toLowerCase(Locale.US);
    var namedAutos =
        StudentAutoRoutines.createNamedAutos(
            hardware.drive(), hardware.superstructure(), hardware.shotCalculator());
    for (var entry : namedAutos.entrySet()) {
      if (entry.getKey().equalsIgnoreCase(selector.trim())) {
        return entry.getValue().withName(entry.getKey());
      }
    }
    for (var entry : namedAutos.entrySet()) {
      if (entry.getKey().toLowerCase(Locale.US).contains(needle)) {
        return entry.getValue().withName(entry.getKey());
      }
    }
    throw new IllegalArgumentException(
        "Unknown autonomous routine '"
            + selector
            + "'. Available routines: "
            + String.join(" | ", namedAutos.keySet()));
  }

  public Command createExampleAutonomousCommand() {
    return StudentAutoRoutines.createExampleSquareCircleAndShootAuto(
        hardware.drive(), hardware.superstructure(), hardware.shotCalculator());
  }
}
