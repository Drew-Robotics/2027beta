// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.io.IOException;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.stream.DoubleStream;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.command3.Scheduler;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogProtobufValue;
import org.wpilib.telemetry.MockTelemetryBackend.LogStringValue;
import org.wpilib.telemetry.MockTelemetryBackend.LogStructValue;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// One scripted run, made once: the real drive mechanism launches, reverses and strafes at full
// speed between the hubs until its wheels slip, then stops where both cameras see tags.
// PhotonLib schedules frames on the HAL clock, so the clock is paused and stepped here, and the
// noise comes from a fixed seed.
@ResourceLock("timing")
class VisionCorrectionTest {
  private static final double LOOP = 0.005;
  private static final Pose2d START = new Pose2d(0, 0, Rotation2d.PI);
  private static final double SPEED = 4.0;

  // Short enough that the drift leaves the front camera clear of the red hub, which hides every
  // tag from it up close.
  private static final double LEG = 0.3;
  // Long enough after stopping for the last frame captured on the move to have landed.
  private static final double STOPPING = 0.5;
  private static final double STOPPED = 1.5;

  // A camera solved through another's mount is off by the difference between the two, which for
  // a pair facing opposite ways is half a turn even where the translations cancel.
  private static final double OWN_MOUNT_DISTANCE = 0.15;
  private static final double OWN_MOUNT_HEADING_DEGREES = 5;

  @TempDir static Path logDir;

  private static MockTelemetryBackend backend;
  private static DataLogWriter dataLog;
  private static Path logFile;
  private static Drive drive;
  private static PoseEstimator estimator;
  private static Vision vision;

  private static boolean slipped;
  private static Pose3d truth;
  private static Pose3d lastLookedFrom;
  private static int stoppedFrom;

  @BeforeAll
  static void driveTheScript() throws IOException {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    // The mock clones what it is handed and warns for every value it cannot; nothing here mutates.
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    logFile = logDir.resolve("vision.wpilog");
    dataLog = new DataLogWriter(logFile.toString());
    var log =
        new TelemetryTable(
            new MultiTelemetryBackend(backend, new DataLogTelemetryBackend(dataLog, "")));

    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    estimator =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            START,
            log.getTable("Drive"));
    vision =
        new Vision(
            VisionConstants.VISION.withSimSeed(8852),
            estimator,
            drive,
            log.getTable("Vision"),
            log.getTable("Sim"));

    drive.simulationStart();
    drive.placeInSim(START);
    estimator.resetPose(START);

    // Robot-relative: the robot faces -X, so "forward" drives at the red hub.
    var legs =
        List.of(
            new ChassisVelocities(SPEED, 0, 0),
            new ChassisVelocities(-SPEED, 0, 0),
            new ChassisVelocities(0, SPEED, 0),
            new ChassisVelocities(0, -SPEED, 0),
            new ChassisVelocities(SPEED, 0, 0),
            new ChassisVelocities(-SPEED, 0, 0),
            new ChassisVelocities(0, -SPEED, 0),
            new ChassisVelocities(0, SPEED, 0));
    for (var leg : legs) {
      run(leg, LEG);
    }
    run(new ChassisVelocities(), STOPPING);
    stoppedFrom = backend.getActions().size();
    run(new ChassisVelocities(), STOPPED);
    truth = drive.truePose().orElseThrow();
    // Closed rather than flushed: a flush leaves the last loop's records behind.
    dataLog.close();
  }

  private static void run(ChassisVelocities velocities, double seconds) {
    int loops = (int) Math.round(seconds / LOOP);
    for (int i = 0; i < loops; i++) {
      // Robot.robotPeriodic's order, then simulationPeriodic's.
      drive.updateSteerSeeds();
      drive.updateYawRateHistory();
      estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      vision.periodic();
      drive.setVelocities(velocities);
      lastLookedFrom = drive.truePose().orElseThrow();
      vision.updateSim();
      drive.updateSim();
      var slip = backend.getLastValue("/Sim/ModuleSlip", boolean[].class);
      for (int wheel = 0; slip != null && wheel < slip.length; wheel++) {
        slipped |= slip[wheel];
      }
      SimHooks.stepTiming(LOOP);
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
  void theEstimateEndsCloserToTheTruePoseThanOdometryDoes() {
    double odometryError = error(estimator.getOdometryOnlyPose());
    double estimateError = error(estimator.getEstimatedPose3d());

    assertTrue(slipped, "no wheel slipped, so odometry had nothing to drift from");
    assertTrue(odometryError > 0.05, "odometry drifted only " + odometryError + " m");
    assertTrue(
        estimateError < odometryError,
        "estimate is " + estimateError + " m off, odometry " + odometryError + " m, at " + truth);
  }

  @Test
  void everyCameraMeasuresTheTruePoseThroughItsOwnMount() {
    assertTrue(VisionConstants.VISION.cameras().size() >= 2, "only one camera");
    for (var camera : VisionConstants.VISION.cameras()) {
      var measurements =
          stoppedValues("/Vision/Cameras/" + camera.name() + "/Measurement").stream()
              .map(v -> ((Pose3d) ((LogStructValue<?>) v).value()).toPose2d())
              .toList();
      assertFalse(measurements.isEmpty(), camera.name() + " measured nothing once stopped");
      double distance =
          median(
              measurements.stream()
                  .mapToDouble(
                      m -> m.getTranslation().getDistance(truth.toPose2d().getTranslation())));
      double heading =
          median(
              measurements.stream()
                  .mapToDouble(
                      m ->
                          Math.abs(
                              m.getRotation().minus(truth.toPose2d().getRotation()).getDegrees())));
      assertTrue(
          distance < OWN_MOUNT_DISTANCE,
          camera.name() + " measures " + distance + " m from the true pose");
      assertTrue(
          heading < OWN_MOUNT_HEADING_DEGREES,
          camera.name() + " measures " + heading + " degrees off the true heading");
    }
  }

  private static double median(DoubleStream values) {
    var sorted = values.sorted().toArray();
    return sorted[sorted.length / 2];
  }

  @Test
  void everyCameraLogsWhatItSawAndWhatBecameOfIt() {
    for (var camera : VisionConstants.VISION.cameras()) {
      var table = "/Vision/Cameras/" + camera.name() + "/";
      var results = values(table + "Result", 0);
      assertFalse(results.isEmpty(), camera.name() + " logged no result");
      assertInstanceOf(
          PhotonPipelineResult.class, ((LogProtobufValue<?>) results.getLast()).value());

      var measurements = values(table + "Measurement", 0).size();
      assertTrue(measurements > 0, camera.name() + " logged no measurement");
      assertEquals(measurements, values(table + "Accepted", 0).size(), "a verdict per measurement");
      assertEquals(measurements, values(table + "StdDevs", 0).size(), "deviations per measurement");
      assertTrue(values(table + "Accepted", 0).contains(true), camera.name() + " accepted nothing");
      assertEquals(4, ((double[]) values(table + "StdDevs", 0).getLast()).length);

      assertEquals(
          camera.robotToCamera(),
          ((LogStructValue<?>) values(table + "RobotToCamera", 0).getFirst()).value());
      assertEquals(9, ((double[]) values(table + "Intrinsics", 0).getLast()).length);

      var simTable = "/Sim/Vision/" + camera.name() + "/";
      var cameraPose =
          (Pose3d) ((LogStructValue<?>) values(simTable + "TruePose", 0).getLast()).value();
      var expected = lastLookedFrom.plus(camera.robotToCamera());
      assertEquals(0, cameraPose.getTranslation().getDistance(expected.getTranslation()), 1e-9);
      assertEquals(2, ((long[]) values(simTable + "Resolution", 0).getLast()).length);
    }
  }

  // The run never leaves the field, and the back camera ends about 6.5 m from its tags, so the
  // pose limits reject nothing in it and it accepts the frames it did before them.
  @Test
  void noFrameBreaksAPoseLimit() {
    for (var camera : VisionConstants.VISION.cameras()) {
      var reasons =
          values("/Vision/Cameras/" + camera.name() + "/Reason", 0).stream()
              .map(v -> ((LogStringValue) v).value())
              .toList();
      assertFalse(reasons.isEmpty(), camera.name() + " logged no verdict");
      for (var limit : List.of("OutsideField", "OffTheFloor", "TagsTooFar")) {
        assertFalse(reasons.contains(limit), camera.name() + " rejected a frame as " + limit);
      }
    }
  }

  // TagCount and StdDevs are written before Strategy for each measurement.
  @Test
  void multiTagFramesKeepTheCoprocessorSolveAndItsStdDevs() {
    int multiTag = 0;
    for (var camera : VisionConstants.VISION.cameras()) {
      var table = "/Vision/Cameras/" + camera.name() + "/";
      Number tagCount = null;
      double[] stdDevs = null;
      for (var action : backend.getActions()) {
        if (action.path().equals(table + "TagCount") && action.value() instanceof Number n) {
          tagCount = n;
        } else if (action.path().equals(table + "StdDevs")
            && action.value() instanceof double[] d) {
          stdDevs = d;
        } else if (action.path().equals(table + "Strategy")
            && action.value() instanceof LogStringValue strategy
            && strategy.value().equals("MULTI_TAG_PNP_ON_COPROCESSOR")) {
          multiTag++;
          assertTrue(tagCount.intValue() >= 2, camera.name() + " solved " + tagCount + " tags");
          assertTrue(
              Double.isFinite(stdDevs[3]),
              camera.name() + " gave a multi-tag frame no rotation std dev");
        }
      }
    }
    assertTrue(multiTag > 0, "no multi-tag frame");
  }

  @Test
  void everyFrameReachesTheLogFile() throws IOException {
    var names = new HashMap<Integer, String>();
    var records = new HashMap<String, Integer>();
    for (var record : new DataLogReader(logFile.toString())) {
      if (record.isStart()) {
        names.put(record.getStartData().entry, record.getStartData().name);
      } else if (!record.isControl()) {
        records.merge(names.get(record.getEntry()), 1, Integer::sum);
      }
    }
    for (var camera : VisionConstants.VISION.cameras()) {
      var path = "/Vision/Cameras/" + camera.name() + "/Result";
      assertEquals(values(path, 0).size(), records.getOrDefault(path, 0), path);
    }
  }

  private static List<Object> stoppedValues(String path) {
    return values(path, stoppedFrom);
  }

  private static List<Object> values(String path, int from) {
    var actions = backend.getActions();
    return actions.subList(from, actions.size()).stream()
        .filter(a -> a.path().equals(path))
        .map(MockTelemetryBackend.Action::value)
        .filter(v -> !(v instanceof MockTelemetryBackend.KeepDuplicateValue))
        .toList();
  }

  private static double error(Pose3d pose) {
    return pose.toPose2d().getTranslation().getDistance(truth.toPose2d().getTranslation());
  }
}
