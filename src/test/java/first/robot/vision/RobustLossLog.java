// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import first.robot.vision.FactorGraphEstimate.Loss;
import first.robot.vision.FactorGraphEstimate.Noise;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

// One seed and script a class, so Gradle runs them side by side in their own JVMs.
abstract class RobustLossLog {
  private static final List<String> TUNING_FAULTS =
      List.of(
          "none",
          "corner noise 2 px",
          "2 % of tags off by 40 px",
          "10 % of tags off by 40 px",
          "mount 15 mm, 3°");

  private final long seed;
  private final boolean hits;
  private final boolean tuning;

  RobustLossLog(long seed, boolean hits, boolean tuning) {
    this.seed = seed;
    this.hits = hits;
    this.tuning = tuning;
  }

  private static Map<String, Noise> losses(boolean tuning) {
    var plain = GtsamSweepLog.TUNED;
    var all = new LinkedHashMap<String, Noise>();
    all.put("plain", plain);
    for (var loss : List.of(Loss.HUBER, Loss.CAUCHY)) {
      for (double at : new double[] {1.5, 3, 6, 12}) {
        all.put(loss + "-" + at, plain.with(loss, at));
      }
    }
    if (!tuning) {
      all.keySet().retainAll(List.of(("plain," + System.getProperty("robust.best")).split(",")));
    }
    return all;
  }

  @Test
  void run() throws IOException {
    TelemetryRegistry.setReportWarning((path, message) -> {});
    var comparison = new EstimatorComparison(new TelemetryTable(new DiscardTelemetryBackend()));
    var losses = losses(tuning);
    var conditions = new ArrayList<EstimatorTrial.Condition>();
    var labels = new ArrayList<String>();
    for (var fault : GtsamSweepLog.FAULTS) {
      if (tuning && !TUNING_FAULTS.contains(fault.name())) {
        continue;
      }
      for (var loss : losses.entrySet()) {
        conditions.add(fault.with(loss.getValue(), 1, "-" + loss.getKey()));
        labels.add(fault.name() + ";" + loss.getKey());
      }
    }
    var run =
        comparison.run(
            hits ? new ComparisonScripts.Contact() : new ComparisonScripts.Cruise(15),
            VisionConstants.VISION.cameras(),
            conditions,
            seed,
            "robust");
    var lines = new StringBuilder();
    for (int i = 0; i < labels.size(); i++) {
      var trial = run.trials().get(i);
      if (labels.get(i).endsWith(";plain")) {
        write(lines, labels.get(i).replace(";plain", ";current"), trial.currentPoses, run, 0);
      }
      write(lines, labels.get(i), trial.graphPoses, run, trial.graphFailures());
    }
    var out = Path.of(System.getProperty("robust.out"));
    Files.createDirectories(out);
    Files.writeString(out.resolve(getClass().getSimpleName() + ".csv"), lines);
  }

  private static void write(
      StringBuilder lines,
      String label,
      List<Pose3d> poses,
      EstimatorComparison.Run run,
      int failures) {
    lines.append(label).append(';').append(failures).append(';');
    for (int i = 0; i < poses.size(); i++) {
      lines
          .append(ErrorSummary.translationError(poses.get(i), run.truth().get(i)))
          .append(i + 1 < poses.size() ? "," : "\n");
    }
  }

  static class TuneLap101 extends RobustLossLog {
    TuneLap101() {
      super(101, false, true);
    }
  }

  static class TuneLap102 extends RobustLossLog {
    TuneLap102() {
      super(102, false, true);
    }
  }

  static class TuneLap103 extends RobustLossLog {
    TuneLap103() {
      super(103, false, true);
    }
  }

  static class TuneHits101 extends RobustLossLog {
    TuneHits101() {
      super(101, true, true);
    }
  }

  static class TuneHits102 extends RobustLossLog {
    TuneHits102() {
      super(102, true, true);
    }
  }

  static class TuneHits103 extends RobustLossLog {
    TuneHits103() {
      super(103, true, true);
    }
  }

  static class ScoreLap1 extends RobustLossLog {
    ScoreLap1() {
      super(1, false, false);
    }
  }

  static class ScoreLap2 extends RobustLossLog {
    ScoreLap2() {
      super(2, false, false);
    }
  }

  static class ScoreLap3 extends RobustLossLog {
    ScoreLap3() {
      super(3, false, false);
    }
  }

  static class ScoreLap4 extends RobustLossLog {
    ScoreLap4() {
      super(4, false, false);
    }
  }

  static class ScoreLap5 extends RobustLossLog {
    ScoreLap5() {
      super(5, false, false);
    }
  }

  static class ScoreHits1 extends RobustLossLog {
    ScoreHits1() {
      super(1, true, false);
    }
  }

  static class ScoreHits2 extends RobustLossLog {
    ScoreHits2() {
      super(2, true, false);
    }
  }

  static class ScoreHits3 extends RobustLossLog {
    ScoreHits3() {
      super(3, true, false);
    }
  }

  static class ScoreHits4 extends RobustLossLog {
    ScoreHits4() {
      super(4, true, false);
    }
  }

  static class ScoreHits5 extends RobustLossLog {
    ScoreHits5() {
      super(5, true, false);
    }
  }
}
