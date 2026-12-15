// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogStructValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The robot parked about five metres from the red hub's front tags, where the model trusts vision
// least of anywhere the cameras still see two, with the estimate seeded half a metre and ten
// degrees off it, first disabled and then enabled. Every accepted frame also goes, in the same
// loop, to a second estimator with the model's std devs alone, so both see the same frames and
// odometry and differ only by the disabled factor.
@ResourceLock("timing")
class DisabledVisionTrustTest {
  private static final double LOOP = 0.005;
  private static final Pose2d TRUE_POSE = new Pose2d(2.2, -0.18, Rotation2d.fromDegrees(165));
  private static final Pose2d SEED = new Pose2d(2.5, 0.22, Rotation2d.fromDegrees(175));
  private static final double RUN = 10.0;

  private static final double CONVERGED_METRES = 0.05;
  private static final double CONVERGED_DEGREES = 1.0;

  // Measured with seed 8852 and a factor of 0.3: 0.065 s with the switch, 0.120 s without. The
  // baseline is already a few frames, because the model's std devs sit well under the state's.
  private static final double CONVERGES_WITHIN = 0.1;
  private static final double SLOWER_WITHOUT = 1.5;

  private static final String ESTIMATOR_STD_DEVS = "/Drive/Vision/StdDevs";

  private record Frame(double[] model, double[] logged) {}

  private record Run(
      List<Pose3d> estimate, List<Pose3d> baseline, List<Frame> frames, List<double[]> handed) {
    Run() {
      this(new ArrayList<>(), new ArrayList<>(), new ArrayList<>(), new ArrayList<>());
    }
  }

  private static MockTelemetryBackend backend;
  private static Drive drive;
  private static PoseEstimator estimator;
  private static PoseEstimator baseline;
  private static Vision vision;
  private static int readFrom;
  private static final Map<Boolean, Run> RUNS = new HashMap<>();

  @BeforeAll
  static void park() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    // One sample per measurement, so they pair with the cameras' own.
    log.getTable("Drive").getTable("Vision").keepDuplicates("StdDevs");

    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    estimator = estimator(log.getTable("Drive"));
    baseline = estimator(log.getTable("Baseline"));
    vision =
        new Vision(
            VisionConstants.VISION.withSimSeed(8852),
            estimator,
            drive,
            log.getTable("Vision"),
            log.getTable("Sim"));

    drive.simulationStart();
    drive.placeInSim(TRUE_POSE);

    // The simulated Driver Station starts disabled.
    park(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    park(true);
  }

  private static PoseEstimator estimator(TelemetryTable log) {
    return new PoseEstimator(
        drive.getKinematics(), drive.getGyroOrientation(), drive.getModulePositions(), SEED, log);
  }

  private static void park(boolean enabled) {
    estimator.resetPose(SEED);
    baseline.resetPose(SEED);
    var run = new Run();
    for (int i = 0; i < Math.round(RUN / LOOP); i++) {
      drive.updateSteerSeeds();
      drive.updateYawRateHistory();
      estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      baseline.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      vision.periodic();
      replayAcceptedFrames(run);
      run.estimate().add(estimator.getEstimatedPose3d());
      run.baseline().add(baseline.getEstimatedPose3d());
      drive.updateSim();
      vision.updateSim();
      SimHooks.stepTiming(LOOP);
    }
    RUNS.put(enabled, run);
  }

  private static final class CameraFrame {
    Pose3d measurement;
    double capture;
    double distance;
    int tagCount;
    double[] stdDevs;
  }

  // Vision logs a frame's pose, capture time, distance, tag count and std devs before its verdict,
  // and the estimator logs what it was handed after it.
  private static void replayAcceptedFrames(Run run) {
    var actions = backend.getActions();
    var unread = new ArrayList<>(actions.subList(readFrom, actions.size()));
    readFrom = actions.size();
    var cameras = new HashMap<String, Camera>();
    for (var camera : VisionConstants.VISION.cameras()) {
      cameras.put("/Vision/Cameras/" + camera.name() + "/", camera);
    }
    var pending = new HashMap<Camera, CameraFrame>();
    for (var action : unread) {
      var value = action.value();
      if (value instanceof MockTelemetryBackend.KeepDuplicateValue
          || value instanceof MockTelemetryBackend.SetPropertyValue) {
        continue;
      }
      if (action.path().equals(ESTIMATOR_STD_DEVS)) {
        run.handed().add((double[]) value);
        continue;
      }
      int slash = action.path().lastIndexOf('/') + 1;
      var camera = cameras.get(action.path().substring(0, slash));
      if (camera == null) {
        continue;
      }
      var frame = pending.computeIfAbsent(camera, c -> new CameraFrame());
      switch (action.path().substring(slash)) {
        case "Measurement" -> frame.measurement = (Pose3d) ((LogStructValue<?>) value).value();
        case "Timestamp" -> frame.capture = (Double) value;
        case "AverageTagDistance" -> frame.distance = (Double) value;
        case "TagCount" -> frame.tagCount = ((Number) value).intValue();
        case "StdDevs" -> frame.stdDevs = (double[]) value;
        case "Accepted" -> {
          if ((Boolean) value) {
            var model =
                VisionConstants.VISION
                    .stdDevModel()
                    .stdDevs(frame.distance, frame.tagCount, camera.stdDevFactor());
            baseline.visionUpdate(frame.measurement, frame.capture, model);
            run.frames().add(new Frame(model.getData(), frame.stdDevs));
          }
        }
        default -> {}
      }
    }
  }

  @AfterAll
  static void close() {
    vision.close();
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @Test
  void bothCamerasKeepSeeingTags() {
    for (var enabled : List.of(false, true)) {
      int frames = RUNS.get(enabled).frames().size();
      assertTrue(frames > 100, "only " + frames + " frames, enabled " + enabled);
    }
  }

  @Test
  void disabledTheStdDevsAreTheModelsTimesTheFactor() {
    for (var frame : RUNS.get(false).frames()) {
      var scaled =
          Arrays.stream(frame.model())
              .map(sigma -> sigma * VisionConstants.DISABLED_STD_DEV_FACTOR)
              .toArray();
      assertArrayEquals(scaled, frame.logged());
    }
  }

  @Test
  void enabledTheStdDevsAreExactlyTheModels() {
    for (var frame : RUNS.get(true).frames()) {
      assertArrayEquals(frame.model(), frame.logged());
    }
  }

  @Test
  void eachCameraLogsTheStdDevsTheEstimatorWasHanded() {
    for (var enabled : List.of(false, true)) {
      var run = RUNS.get(enabled);
      assertEquals(run.frames().size(), run.handed().size(), "enabled " + enabled);
      for (int i = 0; i < run.handed().size(); i++) {
        assertArrayEquals(run.handed().get(i), run.frames().get(i).logged(), "frame " + i);
      }
    }
  }

  @Test
  void disabledTheEstimateConvergesOnTheTruePoseFaster() {
    var run = RUNS.get(false);
    double with = timeToConverge(run.estimate());
    double without = timeToConverge(run.baseline());
    System.out.printf("Converged disabled in %.3f s; without the switch %.3f s%n", with, without);
    assertTrue(with <= CONVERGES_WITHIN, "converged in " + with + " s");
    assertTrue(
        without >= SLOWER_WITHOUT * with,
        "with the switch " + with + " s, without it " + without + " s");
  }

  // From the reset to the first loop after which the estimate never again leaves the bounds.
  private static double timeToConverge(List<Pose3d> estimates) {
    int last = -1;
    for (int i = 0; i < estimates.size(); i++) {
      var pose = estimates.get(i).toPose2d();
      double metres = pose.getTranslation().getDistance(TRUE_POSE.getTranslation());
      double degrees = Math.abs(pose.getRotation().minus(TRUE_POSE.getRotation()).getDegrees());
      if (metres >= CONVERGED_METRES || degrees >= CONVERGED_DEGREES) {
        last = i;
      }
    }
    assertTrue(last < estimates.size() - 1, "never converged");
    return (last + 1) * LOOP;
  }
}
