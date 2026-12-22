// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Degrees;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

// A tool, not a gate: writes the tables behind docs/research/gtsam-comparison.md. Run with
// ./gradlew gtsamSweep. Tuning and results never share a seed.
@ResourceLock("timing")
class GtsamSweepLog {
  static final double SHIPPED = 1;
  static final double RETUNED = 3;
  static final FactorGraphEstimate.Noise TUNED = new FactorGraphEstimate.Noise(0.005, 0.001, 0.5);
  // What PhotonLocalizer uses until it is told otherwise.
  static final FactorGraphEstimate.Noise LIBRARY = new FactorGraphEstimate.Noise(0.1, 0.1, 0.5);

  private static final long[] TUNING_SEEDS = {101, 102, 103};
  private static final long[] SEEDS = {1, 2, 3, 4, 5};
  private static final double RECOVERED_METRES = 0.05;
  private static final Transform3d MOUNTED_RIGHT = new Transform3d();

  private static final List<Integer> RED_HUB = List.of(2, 3, 4, 5, 8, 9, 10, 11);
  // Robot2026's "UpperPortCamera", from its Constants.java at 6e130c4.
  private static final Camera UPPER_PORT =
      new Camera(
          "upperPort",
          new Transform3d(
              0.108320,
              -0.038100,
              0.711926,
              new Rotation3d(Degrees.zero(), Degrees.of(-15), Degrees.zero())));

  private final StringBuilder report = new StringBuilder();
  private final EstimatorComparison comparison;

  GtsamSweepLog() {
    TelemetryRegistry.setReportWarning((path, message) -> {});
    comparison = new EstimatorComparison(new TelemetryTable(new DiscardTelemetryBackend()));
  }

  private record Fault(String name, FrameFaults frames, Transform3d mount, double wheelScale) {
    Fault(String name, FrameFaults frames) {
      this(name, frames, MOUNTED_RIGHT, 1);
    }

    EstimatorTrial.Condition with(FactorGraphEstimate.Noise noise, double stdDevScale, String as) {
      return new EstimatorTrial.Condition(
          (name + as).replaceAll("[^A-Za-z0-9]", ""),
          frames,
          mount,
          wheelScale,
          noise,
          stdDevScale);
    }
  }

  private static Transform3d mountError(double metres, double degrees) {
    return new Transform3d(
        metres,
        metres,
        metres,
        new Rotation3d(Degrees.of(degrees), Degrees.of(degrees), Degrees.of(degrees)));
  }

  private static final List<Fault> FAULTS =
      List.of(
          new Fault("none", FrameFaults.NONE),
          new Fault("focal length +1 %", FrameFaults.calibration(1.01, 0)),
          new Fault("focal length +3 %, centre 8 px", FrameFaults.calibration(1.03, 8)),
          new Fault("mount 5 mm, 1°", FrameFaults.NONE, mountError(0.005, 1), 1),
          new Fault("mount 15 mm, 3°", FrameFaults.NONE, mountError(0.015, 3), 1),
          new Fault("corner noise 1 px", FrameFaults.corners(1)),
          new Fault("corner noise 2 px", FrameFaults.corners(2)),
          new Fault("2 % of tags off by 40 px", FrameFaults.outliers(0.02, 40)),
          new Fault("10 % of tags off by 40 px", FrameFaults.outliers(0.1, 40)),
          new Fault("timestamp jitter 5 ms", FrameFaults.jitter(0.005)),
          new Fault("timestamp jitter 15 ms", FrameFaults.jitter(0.015)),
          new Fault("wheels worn 2 %", FrameFaults.NONE, MOUNTED_RIGHT, 1.02),
          new Fault(
              "all the mild ones",
              new FrameFaults(1.01, 0, 1, 0.02, 40, 0.005),
              mountError(0.005, 1),
              1.02));

  // The four columns every result table has.
  private enum Method {
    SHIPPED_CURRENT("current"),
    RETUNED_CURRENT("current, std devs ×3"),
    TUNED_GRAPH("GTSAM"),
    LIBRARY_GRAPH("GTSAM, library noise");

    final String title;

    Method(String title) {
      this.title = title;
    }

    List<Pose3d> poses(EstimatorTrial first, EstimatorTrial second) {
      return switch (this) {
        case SHIPPED_CURRENT -> first.currentPoses;
        case RETUNED_CURRENT -> second.currentPoses;
        case TUNED_GRAPH -> first.graphPoses;
        case LIBRARY_GRAPH -> second.graphPoses;
      };
    }
  }

  private static final class Errors {
    final List<Double> metres = new ArrayList<>();
    final List<Double> degrees = new ArrayList<>();
    final Map<String, List<EstimatorComparison.Recovery>> recoveries = new LinkedHashMap<>();
    int graphFailures;

    void add(EstimatorComparison.Run run, List<Pose3d> poses) {
      for (int i = 0; i < poses.size(); i++) {
        metres.add(ErrorSummary.translationError(poses.get(i), run.truth().get(i)));
        degrees.add(EstimatorComparison.headingError(poses.get(i), run.truth().get(i)));
      }
    }

    void addHits(EstimatorComparison.Run run, List<Pose3d> poses, double end) {
      var hits = ComparisonScripts.Contact.HITS;
      for (int i = 0; i < hits.size(); i++) {
        var hit = hits.get(i);
        double until = i + 1 < hits.size() ? hits.get(i + 1).start() : end;
        recoveries
            .computeIfAbsent(hit.name(), n -> new ArrayList<>())
            .add(
                EstimatorComparison.recovery(
                    run, poses, hit.start(), hit.end(), until, RECOVERED_METRES));
      }
    }
  }

  private static String centimetres(List<Double> metres) {
    var s = ErrorSummary.of(metres.stream().mapToDouble(m -> m * 100).toArray());
    return String.format("%.1f / %.1f / %.1f", s.median(), s.p95(), s.max());
  }

  private static String degrees(List<Double> degrees) {
    var s = ErrorSummary.of(degrees.stream().mapToDouble(d -> d).toArray());
    return String.format("%.2f / %.2f / %.2f", s.median(), s.p95(), s.max());
  }

  @Test
  void writeTheReport() throws IOException {
    tuning();
    var lap = new ComparisonScripts.Cruise(15);
    var contact = new ComparisonScripts.Contact();
    sweep("Lap", lap);
    recoveries(sweep("Lap with hits", contact));
    hubAim();
    var out = Path.of(System.getProperty("gtsam.report", "logs/gtsam-sweep.md"));
    Files.createDirectories(out.getParent());
    Files.writeString(out, report);
  }

  private void tuning() {
    double[] metres = {0.001, 0.002, 0.005, 0.01, 0.1};
    double[] radians = {0.0002, 0.001, 0.003, 0.1};
    double[] scales = {0.3, 1, 3, 10, 30};
    var cases =
        List.of(
            new Fault("lap", FrameFaults.NONE),
            new Fault("hits", FrameFaults.NONE),
            new Fault("worn", FrameFaults.NONE, MOUNTED_RIGHT, 1.02));
    var scores = new LinkedHashMap<String, double[]>();
    for (int c = 0; c < cases.size(); c++) {
      var fault = cases.get(c);
      EstimatorComparison.Script script =
          c == 1 ? new ComparisonScripts.Contact() : new ComparisonScripts.Cruise(15);
      var conditions = new ArrayList<EstimatorTrial.Condition>();
      for (double m : metres) {
        for (double r : radians) {
          conditions.add(
              fault.with(
                  new FactorGraphEstimate.Noise(m, r, 0.5),
                  scales[conditions.size() % scales.length],
                  "-" + conditions.size()));
        }
      }
      for (long seed : TUNING_SEEDS) {
        var run =
            comparison.run(script, VisionConstants.VISION.cameras(), conditions, seed, "tuning");
        for (int i = 0; i < conditions.size(); i++) {
          var trial = run.trials().get(i);
          var noise = trial.condition.noise();
          if (i < scales.length) {
            scores
                    .computeIfAbsent(
                        "current ×" + trial.condition.stdDevScale(), n -> new double[3])[c] +=
                EstimatorComparison.translationErrors(trial.currentPoses, run.truth()).p95();
          }
          scores
                  .computeIfAbsent(
                      String.format(
                          "GTSAM %.1f mm, %.2f mrad",
                          noise.stepMetres() * 1000, noise.stepRadians() * 1000),
                      n -> new double[3])[c] +=
              EstimatorComparison.translationErrors(trial.graphPoses, run.truth()).p95();
        }
      }
    }
    report.append("## Tuning: p95 cm, mean of seeds 101-103\n\n");
    report.append(
        "| setting | lap | hits | worn wheels | geometric mean |\n|---|---|---|---|---|\n");
    scores.forEach(
        (name, sums) -> {
          var p95 = Arrays.stream(sums).map(s -> s / TUNING_SEEDS.length * 100).toArray();
          report.append(
              String.format(
                  "| %s | %.2f | %.2f | %.2f | %.2f |%n",
                  name, p95[0], p95[1], p95[2], Math.cbrt(p95[0] * p95[1] * p95[2])));
        });
  }

  private Map<String, Map<Method, Errors>> sweep(String title, EstimatorComparison.Script script) {
    var conditions = new ArrayList<EstimatorTrial.Condition>();
    for (var fault : FAULTS) {
      conditions.add(fault.with(TUNED, SHIPPED, "-a"));
      conditions.add(fault.with(LIBRARY, RETUNED, "-b"));
    }
    var results = new LinkedHashMap<String, Map<Method, Errors>>();
    for (long seed : SEEDS) {
      var run = comparison.run(script, VisionConstants.VISION.cameras(), conditions, seed, title);
      for (int f = 0; f < FAULTS.size(); f++) {
        var first = run.trials().get(2 * f);
        var second = run.trials().get(2 * f + 1);
        for (var method : Method.values()) {
          var errors =
              results
                  .computeIfAbsent(FAULTS.get(f).name(), n -> new LinkedHashMap<>())
                  .computeIfAbsent(method, m -> new Errors());
          var poses = method.poses(first, second);
          errors.add(run, poses);
          if (script instanceof ComparisonScripts.Contact) {
            errors.addHits(run, poses, script.seconds());
          }
          if (method == Method.TUNED_GRAPH) {
            errors.graphFailures += first.graphFailures();
          } else if (method == Method.LIBRARY_GRAPH) {
            errors.graphFailures += second.graphFailures();
          }
        }
      }
    }
    table(title + ": translation, median / p95 / max cm", results, e -> centimetres(e.metres));
    table(title + ": heading, median / p95 / max degrees", results, e -> degrees(e.degrees));
    table(title + ": optimizes that threw", results, e -> Integer.toString(e.graphFailures));
    return results;
  }

  private void table(
      String title, Map<String, Map<Method, Errors>> results, Function<Errors, String> cell) {
    report.append("\n## ").append(title).append("\n\n| fault |");
    for (var method : Method.values()) {
      report.append(' ').append(method.title).append(" |");
    }
    report.append("\n|---|---|---|---|---|\n");
    results.forEach(
        (fault, methods) -> {
          report.append("| ").append(fault).append(" |");
          methods.values().forEach(e -> report.append(' ').append(cell.apply(e)).append(" |"));
          report.append('\n');
        });
  }

  private void recoveries(Map<String, Map<Method, Errors>> results) {
    for (var hit : ComparisonScripts.Contact.HITS) {
      table(
          "After the " + hit.name() + ": median peak cm, median (worst) s back under 5 cm",
          results,
          e -> {
            var all = e.recoveries.get(hit.name());
            var peaks = all.stream().mapToDouble(r -> r.peakMetres() * 100).toArray();
            var seconds = all.stream().mapToDouble(r -> r.seconds()).toArray();
            return String.format(
                "%.0f, %.2f (%.2f)",
                ErrorSummary.of(peaks).median(),
                ErrorSummary.of(seconds).median(),
                ErrorSummary.of(seconds).max());
          });
    }
  }

  // The disagreement docs/research/robot2026-match-logs.md §6 measured, solved as that robot did:
  // multi-tag when only hub tags were in it, and otherwise the least ambiguous tag's own PnP.
  private void hubAim() {
    var severe =
        new Fault(
            "all, severe", new FrameFaults(1.03, 8, 2, 0.1, 40, 0.015), mountError(0.015, 3), 1.02);
    var faults =
        List.of(
            FAULTS.getFirst(),
            new Fault("corner noise 1 px", FrameFaults.corners(1)),
            new Fault("corner noise 2 px", FrameFaults.corners(2)),
            new Fault("corner noise 3 px", FrameFaults.corners(3)),
            new Fault("corner noise 4 px", FrameFaults.corners(4)),
            new Fault("2 % of tags off by 40 px", FrameFaults.outliers(0.02, 40)),
            new Fault(
                "corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms",
                new FrameFaults(1.01, 0, 2, 0, 0, 0.005), mountError(0.005, 1), 1),
            FAULTS.getLast(),
            severe);
    var script = new ComparisonScripts.HubAim(30);
    var raw = new LinkedHashMap<String, Map<String, List<Double>>>();
    var results = new LinkedHashMap<String, Map<Method, Errors>>();
    for (long seed : SEEDS) {
      var conditions = new ArrayList<EstimatorTrial.Condition>();
      for (var fault : faults) {
        conditions.add(fault.with(TUNED, SHIPPED, "-a"));
        conditions.add(fault.with(LIBRARY, RETUNED, "-b"));
      }
      var run = comparison.run(script, List.of(UPPER_PORT), conditions, seed, "HubAim");
      for (int f = 0; f < faults.size(); f++) {
        var first = run.trials().get(2 * f);
        var second = run.trials().get(2 * f + 1);
        for (var method : Method.values()) {
          results
              .computeIfAbsent(faults.get(f).name(), n -> new LinkedHashMap<>())
              .computeIfAbsent(method, m -> new Errors())
              .add(run, method.poses(first, second));
        }
        var columns = raw.computeIfAbsent(faults.get(f).name(), n -> new LinkedHashMap<>());
        for (var arrival : first.received) {
          solveAs2026(arrival, columns, first, run);
        }
      }
    }
    report.append("\n## One camera on the hub: its own solves, m\n\n");
    report.append(
        "| fault | against | fixes | median | p90 | p99 | max |\n|---|---|---|---|---|---|---|\n");
    raw.forEach(
        (fault, columns) ->
            columns.forEach(
                (against, errors) -> {
                  var sorted = errors.stream().mapToDouble(d -> d).sorted().toArray();
                  report.append(
                      String.format(
                          "| %s | %s | %d | %.3f | %.3f | %.3f | %.3f |%n",
                          fault,
                          against,
                          sorted.length,
                          sorted[sorted.length / 2],
                          sorted[(int) (sorted.length * 0.9)],
                          sorted[(int) (sorted.length * 0.99)],
                          sorted[sorted.length - 1]));
                }));
    table(
        "One camera on the hub: translation, median / p95 / max cm",
        results,
        e -> centimetres(e.metres));
    table(
        "One camera on the hub: heading, median / p95 / max degrees",
        results,
        e -> degrees(e.degrees));
  }

  private void solveAs2026(
      EstimatorTrial.Arrival arrival,
      Map<String, List<Double>> columns,
      EstimatorTrial trial,
      EstimatorComparison.Run run) {
    var frame = arrival.frame();
    var poses = new PhotonPoseEstimator(comparison.layout(), arrival.camera().robotToCamera());
    var hubTags = frame.targets.stream().filter(t -> RED_HUB.contains(t.fiducialId)).toList();
    if (hubTags.isEmpty()) {
      return;
    }
    var single =
        poses.estimateLowestAmbiguityPose(
            new PhotonPipelineResult(
                frame.metadata.sequenceID,
                frame.metadata.captureTimestampNanos,
                frame.metadata.publishTimestampNanos,
                frame.metadata.timeSinceLastPong,
                hubTags));
    boolean multi =
        frame.multitagResult.isPresent()
            && frame.multitagResult.get().fiducialIDsUsed.stream()
                .allMatch(id -> RED_HUB.contains(id.intValue()));
    var chosen = multi ? poses.estimateCoprocMultiTagPose(frame) : single;
    double capture =
        arrival.time()
            - (frame.metadata.publishTimestampNanos - frame.metadata.captureTimestampNanos) / 1e9;
    chosen.ifPresent(
        e -> {
          var pose = e.estimatedPose.toPose2d();
          add(
              columns,
              "fused pose on arrival, as logged",
              pose,
              trial.currentPoses,
              run,
              arrival.time());
          add(columns, "true pose at capture", pose, run.truth(), run, capture);
        });
    single.ifPresent(
        e ->
            add(
                columns,
                "true pose at capture, single tag only",
                e.estimatedPose.toPose2d(),
                run.truth(),
                run,
                capture));
  }

  private static void add(
      Map<String, List<Double>> columns,
      String name,
      Pose2d pose,
      List<Pose3d> against,
      EstimatorComparison.Run run,
      double time) {
    double at = (time - run.times().getFirst()) / EstimatorComparison.STEP;
    int before = (int) Math.floor(at);
    if (before < 0 || before + 1 >= against.size()) {
      return;
    }
    var reference =
        against
            .get(before)
            .toPose2d()
            .getTranslation()
            .interpolate(against.get(before + 1).toPose2d().getTranslation(), at - before);
    columns
        .computeIfAbsent(name, n -> new ArrayList<>())
        .add(pose.getTranslation().getDistance(reference));
  }
}
