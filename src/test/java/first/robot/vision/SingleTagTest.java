// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Predicate;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Scheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogStringValue;
import org.wpilib.telemetry.MockTelemetryBackend.LogStructValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// One drive at walking pace toward tag 6, on the red trench, 45 degrees off its face on the hub
// side: from 5 m in to 1.6 m nothing else on the field comes into view. Two cameras share one
// mount, one with single-tag frames and one without, each feeding its own estimator, and both
// estimates start half a metre off in x and y.
@ResourceLock("timing")
class SingleTagTest {
  private static final double LOOP = 0.005;
  private static final int TAG = 6;
  private static final Rotation2d APPROACH = Rotation2d.fromDegrees(-45);
  private static final double START_DISTANCE = 5.0;
  private static final double END_DISTANCE = 1.6;
  private static final double SPEED = 0.5;
  private static final double STOPPED = 0.5;
  private static final Transform3d MOUNT =
      new Transform3d(0.3, 0, 0.25, new Rotation3d(0, Math.toRadians(-15), 0));
  private static final Camera ON = new Camera("on", MOUNT);
  private static final Camera OFF = new Camera("off", MOUNT);
  private static final Translation2d OFFSET = new Translation2d(0.5, 0.5);

  private static final double CONVERGED = 0.10;
  private static final double CONVERGE_WITHIN = 3.0;
  private static final double UNCORRECTED = 0.4;
  private static final double HEADING_TOLERANCE = 1e-6;
  private static final double NEAR = 2.0;
  private static final double FAR = 4.0;

  // The share of the residual one accepted frame moved the estimate by.
  private record Pull(double tagDistance, double share) {}

  private record Run(
      PoseEstimator estimator, Vision vision, List<double[]> errors, List<Pull> pulls) {
    Run(PoseEstimator estimator, Vision vision) {
      this(estimator, vision, new ArrayList<>(), new ArrayList<>());
    }
  }

  private static MockTelemetryBackend backend;
  private static Pose3d tag;
  private static Run on;
  private static Run off;
  private static double maxHeadingGap;

  @BeforeAll
  static void drive() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    tag = Field.loadField(Fields.FRC_2026_REBUILT_WELDED).getTagPose(TAG).orElseThrow();

    var drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    var start =
        new Pose2d(
            tag.toPose2d()
                .getTranslation()
                .plus(new Translation2d(START_DISTANCE, 0).rotateBy(APPROACH)),
            APPROACH.plus(Rotation2d.PI));
    on = run(drive, start, ON, true, log.getTable("Drive"));
    off = run(drive, start, OFF, false, log.getTable("Off"));

    drive.simulationStart();
    drive.placeInSim(start);
    var seed = new Pose2d(start.getTranslation().plus(OFFSET), start.getRotation());
    on.estimator().resetPose(seed);
    off.estimator().resetPose(seed);

    int driving = (int) Math.round((START_DISTANCE - END_DISTANCE) / SPEED / LOOP);
    int loops = driving + (int) Math.round(STOPPED / LOOP);
    for (int i = 0; i < loops; i++) {
      // Robot.robotPeriodic's order, then simulationPeriodic's.
      drive.updateSteerSeeds();
      drive.updateYawRateHistory();
      var truth = drive.truePose().orElseThrow();
      for (var run : List.of(on, off)) {
        run.estimator().odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
        var before = run.estimator().getEstimatedPose();
        int from = backend.getActions().size();
        run.vision().periodic();
        var after = run.estimator().getEstimatedPose();
        if (run == on && values("/Vision/Cameras/on/Accepted", from).equals(List.of(true))) {
          var residual =
              (Transform3d)
                  backend.getLastValue("/Drive/Vision/Residual", LogStructValue.class).value();
          run.pulls()
              .add(
                  new Pull(
                      truth.plus(MOUNT).getTranslation().getDistance(tag.getTranslation()),
                      after.getTranslation().getDistance(before.getTranslation())
                          / residual.getTranslation().toTranslation2d().getNorm()));
        }
        run.errors()
            .add(
                new double[] {
                  i * LOOP, after.getTranslation().getDistance(truth.toPose2d().getTranslation())
                });
      }
      var fused = on.estimator().getEstimatedPose3d().getRotation().toRotation2d();
      var odometry = on.estimator().getOdometryOnlyPose().getRotation().toRotation2d();
      maxHeadingGap = Math.max(maxHeadingGap, Math.abs(fused.minus(odometry).getRadians()));

      drive.setVelocities(
          i < driving ? new ChassisVelocities(SPEED, 0, 0) : new ChassisVelocities());
      on.vision().updateSim();
      off.vision().updateSim();
      drive.updateSim();
      SimHooks.stepTiming(LOOP);
    }
  }

  private static Run run(
      Drive drive, Pose2d start, Camera camera, boolean singleTagFrames, TelemetryTable log) {
    var estimator =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            start,
            log);
    var config =
        new VisionConfig(
                List.of(camera),
                VisionConstants.VISION.stdDevModel(),
                VisionConstants.VISION.maxYawRate(),
                8852)
            .withSingleTagFrames(singleTagFrames);
    var root = new TelemetryTable(backend);
    return new Run(
        estimator,
        new Vision(config, estimator, drive, root.getTable("Vision"), root.getTable("Sim")));
  }

  @AfterAll
  static void close() {
    on.vision().close();
    off.vision().close();
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @Test
  void neitherCameraEverSeesMoreThanOneTag() {
    for (var camera : List.of(ON, OFF)) {
      var frames = values("/Sim/Vision/" + camera.name() + "/VisibleTags", 0);
      assertFalse(frames.isEmpty(), camera.name() + " had no frame");
      for (var frame : frames) {
        assertTrue(((long[]) frame).length <= 1, "saw " + Arrays.toString((long[]) frame));
      }
      assertTrue(
          frames.stream().anyMatch(f -> Arrays.equals((long[]) f, new long[] {TAG})),
          camera.name() + " never saw tag " + TAG);
    }
  }

  @Test
  void aSingleTagFrameIsAcceptedAndLoggedAsOne() {
    var table = "/Vision/Cameras/on/";
    var strategies = values(table + "Strategy", 0);
    var verdicts = values(table + "Accepted", 0);
    assertEquals(verdicts.size(), strategies.size(), "a strategy per verdict");
    assertTrue(verdicts.contains(true), "accepted nothing");
    assertEquals("PNP_DISTANCE_TRIG_SOLVE", ((LogStringValue) strategies.getLast()).value());
    assertEquals("", backend.getLastValue(table + "Reason", LogStringValue.class).value());
    assertEquals(1, backend.getLastValue(table + "TagCount", Integer.class));

    var stdDevs = backend.getLastValue("/Drive/Vision/StdDevs", double[].class);
    assertTrue(Double.isFinite(stdDevs[0]) && Double.isFinite(stdDevs[1]), "no x-y trust");
    assertEquals(Double.POSITIVE_INFINITY, stdDevs[2]);
    assertEquals(Double.POSITIVE_INFINITY, stdDevs[3]);
  }

  @Test
  void singleTagFramesCorrectTheTranslation() {
    double error =
        on.errors().stream().filter(e -> e[0] >= CONVERGE_WITHIN).findFirst().orElseThrow()[1];
    assertTrue(error < CONVERGED, "still " + error + " m off after " + CONVERGE_WITHIN + " s");
  }

  @Test
  void withoutSingleTagFramesTheOffsetStays() {
    double least = off.errors().stream().mapToDouble(e -> e[1]).min().orElseThrow();
    assertTrue(least > UNCORRECTED, "came within " + least + " m with single-tag frames off");
    assertTrue(values("/Off/Vision/Measurement", 0).isEmpty(), "a measurement reached it");
  }

  @Test
  void aSingleTagFrameNeverMovesTheHeading() {
    assertTrue(
        maxHeadingGap < HEADING_TOLERANCE,
        "fused heading left odometry's by " + maxHeadingGap + " rad");
  }

  @Test
  void nearFramesPullHarderThanFarOnes() {
    double near = medianPull(p -> p.tagDistance() < NEAR);
    double far = medianPull(p -> p.tagDistance() > FAR);
    assertTrue(near > far, "near frames pull " + near + " of the residual, far ones " + far);
  }

  private static double medianPull(Predicate<Pull> bin) {
    var sorted = on.pulls().stream().filter(bin).mapToDouble(Pull::share).sorted().toArray();
    assertTrue(sorted.length > 0, "no frame in the bin");
    return sorted[sorted.length / 2];
  }

  private static List<Object> values(String path, int from) {
    var actions = backend.getActions();
    return actions.subList(from, actions.size()).stream()
        .filter(a -> a.path().equals(path))
        .map(MockTelemetryBackend.Action::value)
        .filter(v -> !(v instanceof MockTelemetryBackend.KeepDuplicateValue))
        .toList();
  }
}
