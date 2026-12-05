package frc.lib.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.fluxfig.FluxJson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

/**
 * Stateful, Checkpoint-Resumable 15-Minute Floor Blitz Sequence ({@code Blitz15MinCmd}).
 *
 * <p>Executes 4 independent stages in order and verifies stage pass status ({@link
 * PitSystemCheckCmd#hasPassed()}, {@link HardStopHomingCmd#isHomed()}, {@link
 * ZeroPriorBootstrapCmd#isCompleted()}, and zero wall breaches in {@link ShopStressSuiteCmd})
 * before advancing or persisting the checkpoint, failing closed with {@code Blitz15Min/FailedStage}
 * if any stage fails:
 *
 * <ol>
 *   <li>{@code STAGE_1_PIT_CHECK} ({@link PitSystemCheckCmd})
 *   <li>{@code STAGE_2_HOMING} ({@link HardStopHomingCmd})
 *   <li>{@code STAGE_3_BOOTSTRAP} ({@link ZeroPriorBootstrapCmd})
 *   <li>{@code STAGE_4_STRESS_SUITE} ({@link ShopStressSuiteCmd})
 * </ol>
 */
public class Blitz15MinCmd extends Command {
  public static final Path DEFAULT_CHECKPOINT_PATH = Path.of("/tmp/blitz-progress.json");

  private final PitSystemCheckCmd pitCheck;
  private final HardStopHomingCmd homing;
  private final ZeroPriorBootstrapCmd bootstrap;
  private final ShopStressSuiteCmd stressSuite;
  private final Command[] stages;
  private final String[] stageNames = {
    "STAGE_1_PIT_CHECK", "STAGE_2_HOMING", "STAGE_3_BOOTSTRAP", "STAGE_4_STRESS_SUITE"
  };
  private final Path checkpointPath;

  private int currentStageIndex = 0;
  private boolean activeStageInitialized = false;
  private boolean failed = false;
  private String failedStage = "";

  public Blitz15MinCmd(
      PitSystemCheckCmd pitCheck,
      HardStopHomingCmd homing,
      ZeroPriorBootstrapCmd bootstrap,
      ShopStressSuiteCmd stressSuite) {
    this(pitCheck, homing, bootstrap, stressSuite, DEFAULT_CHECKPOINT_PATH);
  }

  public Blitz15MinCmd(
      PitSystemCheckCmd pitCheck,
      HardStopHomingCmd homing,
      ZeroPriorBootstrapCmd bootstrap,
      ShopStressSuiteCmd stressSuite,
      Path checkpointPath) {
    this.pitCheck = pitCheck;
    this.homing = homing;
    this.bootstrap = bootstrap;
    this.stressSuite = stressSuite;
    this.stages = new Command[] {pitCheck, homing, bootstrap, stressSuite};
    this.checkpointPath = checkpointPath;
    for (Command stage : this.stages) {
      addRequirements(stage.getRequirements().toArray(new Subsystem[0]));
    }
  }

  @Override
  public void initialize() {
    currentStageIndex = readCheckpointStageIndex();
    activeStageInitialized = false;
    failed = false;
    failedStage = "";
    Logger.recordOutput("Blitz15Min/ResumedAtStageIndex", currentStageIndex);
    Logger.recordOutput("Blitz15Min/FailedStage", "");
  }

  @Override
  public void execute() {
    if (failed || currentStageIndex >= stages.length) {
      return;
    }

    Command active = stages[currentStageIndex];
    if (!activeStageInitialized) {
      active.initialize();
      activeStageInitialized = true;
      Logger.recordOutput("Blitz15Min/ActiveStage", stageNames[currentStageIndex]);
    }

    active.execute();
    if (active.isFinished()) {
      active.end(false);
      activeStageInitialized = false;
      if (!didCurrentStagePass()) {
        failed = true;
        failedStage = stageNames[currentStageIndex];
        Logger.recordOutput("Blitz15Min/FailedStage", failedStage);
        DriverStation.reportError(
            "Blitz15Min aborted: "
                + failedStage
                + " failed verification (checkpoint not advanced).",
            false);
        return;
      }
      currentStageIndex++;
      writeCheckpointStageIndex(currentStageIndex);
    }
  }

  private boolean didCurrentStagePass() {
    return switch (currentStageIndex) {
      case 0 -> pitCheck.hasPassed();
      case 1 -> homing.isHomed();
      case 2 -> bootstrap.isCompleted() || bootstrap.wasSkipped();
      case 3 -> stressSuite.getWallBreachCount() == 0;
      default -> false;
    };
  }

  @Override
  public boolean isFinished() {
    return failed || currentStageIndex >= stages.length;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && currentStageIndex < stages.length && activeStageInitialized) {
      stages[currentStageIndex].end(true);
      activeStageInitialized = false;
    }
    Logger.recordOutput("Blitz15Min/FailedStage", failedStage);
    Logger.recordOutput(
        "Blitz15Min/Completed", !interrupted && !failed && currentStageIndex >= stages.length);
  }

  public void resetCheckpoint() {
    currentStageIndex = 0;
    failed = false;
    failedStage = "";
    writeCheckpointStageIndex(0);
  }

  public int getCurrentStageIndex() {
    return currentStageIndex;
  }

  public boolean hasFailed() {
    return failed;
  }

  public String getFailedStage() {
    return failedStage;
  }

  private int readCheckpointStageIndex() {
    if (checkpointPath == null || !Files.exists(checkpointPath)) {
      return 0;
    }
    try {
      String content = Files.readString(checkpointPath, StandardCharsets.UTF_8);
      Map<String, String> parsed = FluxJson.parseFlatObject(content);
      int completed = (int) FluxJson.optionalLong(parsed, "completedStages", 0L);
      return Math.max(0, Math.min(stages.length, completed));
    } catch (IOException | IllegalArgumentException e) {
      DriverStation.reportWarning(
          "Blitz15MinCmd: failed to read checkpoint " + checkpointPath + ": " + e.getMessage(),
          false);
    }
    return 0;
  }

  private void writeCheckpointStageIndex(int completedStages) {
    if (checkpointPath == null) {
      return;
    }
    try {
      if (checkpointPath.getParent() != null) {
        Files.createDirectories(checkpointPath.getParent());
      }
      String json = "{\"completedStages\": " + completedStages + "}\n";
      Files.writeString(checkpointPath, json, StandardCharsets.UTF_8);
    } catch (IOException e) {
      DriverStation.reportWarning(
          "Blitz15MinCmd: failed to write checkpoint " + checkpointPath + ": " + e.getMessage(),
          false);
    }
  }
}
