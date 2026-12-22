// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

// One seeded lap with hits, our estimate and PhotonVision's factor graph fed the same frames. It
// pins that both work, not which is better: that is docs/research/gtsam-comparison.md's job.
@ResourceLock("timing")
class GtsamComparisonTest {
  private static final double WORKING_MEDIAN = 0.05;
  private static final double WORKING_HEADING_DEGREES = 1;
  private static final double RECOVERED = 0.05;

  @TempDir static Path logDir;

  private static Path logFile;
  private static EstimatorComparison.Run run;
  private static EstimatorTrial trial;

  @BeforeAll
  static void drive() throws IOException {
    TelemetryRegistry.setReportWarning((path, message) -> {});
    logFile = logDir.resolve("comparison.wpilog");
    var dataLog = new DataLogWriter(logFile.toString());
    var comparison =
        new EstimatorComparison(new TelemetryTable(new DataLogTelemetryBackend(dataLog, "")));
    var condition =
        new EstimatorTrial.Condition(
            "nominal",
            FrameFaults.NONE,
            new Transform3d(),
            1,
            GtsamSweepLog.TUNED,
            GtsamSweepLog.SHIPPED);
    run =
        comparison.run(
            new ComparisonScripts.Contact(),
            VisionConstants.VISION.cameras(),
            List.of(condition),
            8852,
            "Comparison");
    trial = run.trials().getFirst();
    dataLog.close();
  }

  @AfterAll
  static void close() {
    TelemetryRegistry.reset();
    SimHooks.resumeTiming();
  }

  @Test
  void bothEstimatesFollowTheTruePose() {
    follows("Current", trial.currentPoses);
    follows("GTSAM", trial.graphPoses);
    assertEquals(0, trial.graphFailures(), "optimizes that threw");
  }

  private static void follows(String name, List<Pose3d> poses) {
    var metres = EstimatorComparison.translationErrors(poses, run.truth());
    var degrees = EstimatorComparison.headingErrors(poses, run.truth());
    System.out.printf(
        "%s: %s; heading median %.2f, p95 %.2f, max %.2f degrees%n",
        name, metres, degrees.median(), degrees.p95(), degrees.max());
    assertTrue(metres.median() < WORKING_MEDIAN, name + " translation " + metres);
    assertTrue(degrees.median() < WORKING_HEADING_DEGREES, name + " heading " + degrees.median());
  }

  @Test
  void bothRecoverFromEveryHit() {
    recovers("Current", trial.currentPoses);
    recovers("GTSAM", trial.graphPoses);
  }

  private static void recovers(String name, List<Pose3d> poses) {
    var hits = ComparisonScripts.Contact.HITS;
    double worst = 0;
    for (int i = 0; i < hits.size(); i++) {
      var hit = hits.get(i);
      double until =
          i + 1 < hits.size() ? hits.get(i + 1).start() : new ComparisonScripts.Contact().seconds();
      var recovery =
          EstimatorComparison.recovery(run, poses, hit.start(), hit.end(), until, RECOVERED);
      System.out.printf(
          "%s after the %s: peak %.1f cm, recovered in %.2f s%n",
          name, hit.name(), recovery.peakMetres() * 100, recovery.seconds());
      worst = Math.max(worst, recovery.peakMetres());
      assertTrue(Double.isFinite(recovery.seconds()), name + " never recovered: " + hit.name());
    }
    assertTrue(worst > RECOVERED, "no hit moved the " + name + " estimate off the true pose");
  }

  @Test
  void theEstimatesStdDevsAndTruePoseReachTheLogFile() throws IOException {
    var names = new HashMap<Integer, String>();
    Set<String> written = new HashSet<>();
    for (var record : new DataLogReader(logFile.toString())) {
      if (record.isStart()) {
        names.put(record.getStartData().entry, record.getStartData().name);
      } else if (!record.isControl()) {
        written.add(names.get(record.getEntry()));
      }
    }
    for (var path :
        List.of(
            "/Comparison/TruePose",
            "/Comparison/nominal/Current/Odometry/EstimatedPose",
            "/Comparison/nominal/Gtsam/EstimatedPose",
            "/Comparison/nominal/Gtsam/StdDevs")) {
      assertTrue(written.contains(path), path + " is not in the log: " + written);
    }
  }
}
