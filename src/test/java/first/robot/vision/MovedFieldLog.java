// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import first.robot.vision.FactorGraphEstimate.Loss;
import first.robot.vision.FactorGraphEstimate.Movable;
import first.robot.vision.FactorGraphEstimate.Noise;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

// One seed a class, so Gradle runs them side by side in their own JVMs.
abstract class MovedFieldLog {
  private static final double MOVE_TIME = 8;
  private static final FrameFaults CORNERS = FrameFaults.corners(1);
  private static final Noise PLAIN = GtsamSweepLog.TUNED;
  private static final Noise CAUCHY = PLAIN.with(Loss.CAUCHY, 3);

  private final long seed;
  private final boolean tuning;

  MovedFieldLog(long seed, boolean tuning) {
    this.seed = seed;
    this.tuning = tuning;
  }

  private static EstimatorTrial.Condition condition(
      String name, Noise noise, Set<Integer> only, Movable movable) {
    return new EstimatorTrial.Condition(
        name, CORNERS, new Transform3d(), 1, noise, 1, only, movable);
  }

  private static Movable movable(List<MovedField.Element> elements, double walkMetres) {
    return new Movable(elements, 0.02, Math.toRadians(1), walkMetres, walkMetres * 0.5);
  }

  private List<EstimatorTrial.Condition> conditions(EstimatorComparison comparison) {
    var hub = Set.copyOf(MovedField.RED_HUB.tags());
    var singles = MovedField.singleTags(comparison.layout());
    var all = new LinkedHashMap<String, EstimatorTrial.Condition>();
    all.put("fixed", condition("fixed", PLAIN, Set.of(), Movable.NONE));
    all.put("fixedCauchy", condition("fixedCauchy", CAUCHY, Set.of(), Movable.NONE));
    all.put("hubOnly", condition("hubOnly", CAUCHY, hub, Movable.NONE));
    for (var walk : new double[] {0.001, 0.004, 0.015}) {
      for (var noise : List.of(PLAIN, CAUCHY)) {
        var name = "element" + (noise == CAUCHY ? "Cauchy" : "") + (int) (walk * 1000);
        all.put(name, condition(name, noise, Set.of(), movable(MovedField.ELEMENTS, walk)));
      }
      var name = "eachTagCauchy" + (int) (walk * 1000);
      all.put(name, condition(name, CAUCHY, Set.of(), movable(singles, walk)));
    }
    if (!tuning) {
      all.keySet().retainAll(List.of(System.getProperty("robust.best").split(",")));
    }
    return List.copyOf(all.values());
  }

  @Test
  void run() throws IOException {
    TelemetryRegistry.setReportWarning((path, message) -> {});
    var comparison = new EstimatorComparison(new TelemetryTable(new DiscardTelemetryBackend()));
    var lines = new StringBuilder();
    for (var field :
        List.of(
            MovedField.still(),
            MovedField.hub("hub moved before", 0),
            MovedField.hub("hub moves mid-run", MOVE_TIME),
            MovedField.bentTag(),
            MovedField.everything(seed))) {
      for (var aim : new boolean[] {true, false}) {
        var run =
            comparison.run(
                aim ? new ComparisonScripts.HubAim(16) : new ComparisonScripts.Cruise(12),
                VisionConstants.VISION.cameras(),
                conditions(comparison),
                field,
                seed,
                "moved");
        for (var trial : run.trials()) {
          var name = trial.condition.name();
          var label = field.name() + ";" + (aim ? "aim" : "lap") + ";";
          var centre = MovedField.RED_HUB.centre();
          if (name.equals("fixed") || name.equals("hubOnly")) {
            write(
                lines,
                label + (name.equals("fixed") ? "current" : "currentHubOnly") + ";0",
                run,
                field,
                trial.currentPoses,
                run.times().stream().map(t -> centre).toList());
          }
          write(
              lines,
              label + name + ";" + trial.graphFailures(),
              run,
              field,
              trial.graphPoses,
              trial.graphHubs);
          lines.append("time;").append(aim).append(';').append(name).append(";0;");
          trial.stepMillis().forEach(ms -> lines.append(ms).append(' '));
          lines.append('\n');
        }
      }
    }
    var out = Path.of(System.getProperty("robust.out"));
    Files.createDirectories(out);
    Files.writeString(out.resolve("Moved" + getClass().getSimpleName() + ".csv"), lines);
  }

  // Each sample: seconds, hub error relative to the robot in metres, its bearing error in
  // degrees, and the robot's own field error in metres.
  private static void write(
      StringBuilder lines,
      String label,
      EstimatorComparison.Run run,
      MovedField field,
      List<Pose3d> poses,
      List<Pose3d> hubs) {
    lines.append(label).append(';');
    for (int i = 0; i < poses.size(); i++) {
      double t = run.times().get(i);
      var truth = run.truth().get(i).toPose2d();
      var actual = field.truePose(MovedField.RED_HUB, t).toPose2d().relativeTo(truth);
      var believed = hubs.get(i).toPose2d().relativeTo(poses.get(i).toPose2d());
      var aim =
          actual
              .getTranslation()
              .getAngle()
              .orElseThrow()
              .minus(believed.getTranslation().getAngle().orElseThrow());
      lines
          .append((float) t)
          .append(',')
          .append((float) actual.getTranslation().getDistance(believed.getTranslation()))
          .append(',')
          .append((float) Math.abs(aim.getDegrees()))
          .append(',')
          .append((float) ErrorSummary.translationError(poses.get(i), run.truth().get(i)))
          .append(' ');
    }
    lines.append('\n');
  }

  static class Tune101 extends MovedFieldLog {
    Tune101() {
      super(101, true);
    }
  }

  static class Tune102 extends MovedFieldLog {
    Tune102() {
      super(102, true);
    }
  }

  static class Tune103 extends MovedFieldLog {
    Tune103() {
      super(103, true);
    }
  }

  static class Score1 extends MovedFieldLog {
    Score1() {
      super(1, false);
    }
  }

  static class Score2 extends MovedFieldLog {
    Score2() {
      super(2, false);
    }
  }

  static class Score3 extends MovedFieldLog {
    Score3() {
      super(3, false);
    }
  }

  static class Score4 extends MovedFieldLog {
    Score4() {
      super(4, false);
    }
  }

  static class Score5 extends MovedFieldLog {
    Score5() {
      super(5, false);
    }
  }
}
