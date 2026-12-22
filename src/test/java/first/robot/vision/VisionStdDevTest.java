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
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.Predicate;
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
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogStructValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// One camera facing the red hub's two front tags, first from about five metres and then from
// under two, launching and reversing diagonally until its wheels slip. Every accepted frame goes
// to the real estimator with the model's std devs and, in the same loop, to a second estimator
// with the fixed vector the model replaced, so the two runs see the same frames and odometry.
@ResourceLock("timing")
class VisionStdDevTest {
  private static final double LOOP = 0.005;
  private static final Matrix<N4, N1> FIXED = VecBuilder.fill(0.2, 0.2, 0.4, 0.5);
  private static final Camera CAMERA = VisionConstants.VISION.cameras().getFirst();

  // The red hub's front face is at x = -3.04, with its two tags either side of y = -0.18. Turned
  // 15 degrees off facing it, so the far wall's tags 13 and 14 stay out of view up close. The
  // transit stops on the true pose, which only the route reads.
  private static final Rotation2d HEADING = Rotation2d.fromDegrees(165);
  private static final Pose2d FAR = new Pose2d(2.2, -0.18, HEADING);
  private static final double NEAR_X = -1.1;
  private static final double TRANSIT_SPEED = 1.0;

  // Straight launches barely slip, and with odometry that good the vector that trusts vision
  // least wins by a few millimetres. Diagonal ones drift it by decimetres.
  private static final double LAUNCH_SPEED = 2.8;
  private static final double LEG = 0.3;
  private static final int LAPS = 3;
  private static final double SETTLE = 1.0;

  private static final double NEAR_LIMIT = 2.0;
  private static final double FAR_LIMIT = 4.0;
  private static final double NEAR_MEDIAN_ALLOWANCE = 0.02;
  private static final double MIN_ODOMETRY_DRIFT = 0.1;

  // The median of |N(0, sigma)| is this many sigma.
  private static final double HALF_NORMAL_MEDIAN = 0.6745;

  private enum Segment {
    FAR,
    TRANSIT,
    NEAR
  }

  private record Errors(List<Double> scaled, List<Double> fixed, List<Double> odometry) {
    Errors() {
      this(new ArrayList<>(), new ArrayList<>(), new ArrayList<>());
    }
  }

  private record Frame(Segment segment, double distance, long tagCount, double[] axisResidual) {}

  private static MockTelemetryBackend backend;
  private static Drive drive;
  private static PoseEstimator scaled;
  private static PoseEstimator fixed;
  private static Vision vision;
  private static final TimeInterpolatableBuffer<Pose3d> TRUTH =
      TimeInterpolatableBuffer.createBuffer(2.0);

  private static Segment segment;
  private static int readFrom;
  private static final Map<Segment, Errors> ERRORS = new EnumMap<>(Segment.class);
  private static final List<Frame> FRAMES = new ArrayList<>();
  private static final List<double[]> LOGGED = new ArrayList<>();
  private static final List<double[]> HANDED = new ArrayList<>();

  @BeforeAll
  static void driveTheRoute() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    // One sample per measurement, so they pair with the camera's own.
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
    scaled = estimator(log.getTable("Drive"));
    fixed = estimator(log.getTable("Fixed"));
    var config =
        new VisionConfig(
            List.of(CAMERA),
            VisionConstants.VISION.stdDevModel(),
            VisionConstants.VISION.maxYawRate(),
            8852);
    vision = new Vision(config, scaled, drive, log.getTable("Vision"), log.getTable("Sim"));
    for (var s : Segment.values()) {
      ERRORS.put(s, new Errors());
    }

    drive.simulationStart();
    drive.placeInSim(FAR);
    scaled.resetPose(FAR);
    fixed.resetPose(FAR);

    segment = Segment.FAR;
    slipAbout();
    segment = Segment.TRANSIT;
    var towardTheHub = new Translation2d(-TRANSIT_SPEED, 0).rotateBy(HEADING.unaryMinus());
    var transit = new ChassisVelocities(towardTheHub.getX(), towardTheHub.getY(), 0);
    while (drive.truePose().orElseThrow().getX() > NEAR_X) {
      step(transit);
    }
    run(new ChassisVelocities(), SETTLE);
    segment = Segment.NEAR;
    slipAbout();
    report();
  }

  // Without slip rejection, which would hold the wheels' drift to a centimetre and leave the two
  // vectors nothing to correct.
  private static PoseEstimator estimator(TelemetryTable log) {
    return new PoseEstimator(
        drive.getKinematics(),
        drive.getGyroOrientation(),
        drive.getModulePositions(),
        FAR,
        log,
        false);
  }

  private static void slipAbout() {
    var out = new ChassisVelocities(LAUNCH_SPEED, LAUNCH_SPEED, 0);
    var back = new ChassisVelocities(-LAUNCH_SPEED, -LAUNCH_SPEED, 0);
    for (int lap = 0; lap < LAPS; lap++) {
      for (var leg : List.of(out, back, back, out)) {
        run(leg, LEG);
      }
      run(new ChassisVelocities(), SETTLE);
    }
  }

  private static void run(ChassisVelocities velocities, double seconds) {
    int loops = (int) Math.round(seconds / LOOP);
    for (int i = 0; i < loops; i++) {
      step(velocities);
    }
  }

  // Robot.robotPeriodic's order, then simulationPeriodic's, with the replay and the scoring
  // between them.
  private static void step(ChassisVelocities velocities) {
    drive.updateSteerSeeds();
    drive.updateYawRateHistory();
    scaled.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    fixed.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    vision.periodic();
    replayAcceptedFrames();

    var truth = drive.truePose().orElseThrow();
    var errors = ERRORS.get(segment);
    errors.scaled().add(ErrorSummary.translationError(scaled.getEstimatedPose3d(), truth));
    errors.fixed().add(ErrorSummary.translationError(fixed.getEstimatedPose3d(), truth));
    errors.odometry().add(ErrorSummary.translationError(scaled.getOdometryOnlyPose(), truth));

    drive.setVelocities(velocities);
    // Where VisionSim takes the camera pose from, so a frame's residual is against its capture.
    TRUTH.addSample(Timer.getMonotonicTimestamp(), drive.truePose().orElseThrow());
    vision.updateSim();
    drive.updateSim();
    SimHooks.stepTiming(LOOP);
  }

  // Vision logs a frame's pose, capture time, distance, tag count and std devs before its verdict,
  // and the estimator logs what it was handed after it.
  private static void replayAcceptedFrames() {
    var table = "/Vision/Cameras/" + CAMERA.name() + "/";
    var actions = backend.getActions();
    // Copied, because the replay logs too.
    var unread = new ArrayList<>(actions.subList(readFrom, actions.size()));
    readFrom = actions.size();
    Pose3d measurement = null;
    double capture = 0;
    double distance = 0;
    long tagCount = 0;
    double[] stdDevs = null;
    for (var action : unread) {
      var value = action.value();
      if (value instanceof MockTelemetryBackend.KeepDuplicateValue
          || value instanceof MockTelemetryBackend.SetPropertyValue) {
        continue;
      }
      if (action.path().equals("/Drive/Vision/StdDevs")) {
        HANDED.add((double[]) value);
        continue;
      }
      if (!action.path().startsWith(table)) {
        continue;
      }
      switch (action.path().substring(table.length())) {
        case "Measurement" -> measurement = (Pose3d) ((LogStructValue<?>) value).value();
        case "Timestamp" -> capture = (Double) value;
        case "AverageTagDistance" -> distance = (Double) value;
        case "TagCount" -> tagCount = ((Number) value).longValue();
        case "StdDevs" -> stdDevs = (double[]) value;
        case "Accepted" -> {
          if ((Boolean) value) {
            fixed.visionUpdate(measurement, capture, FIXED);
            LOGGED.add(stdDevs);
            var truth = TRUTH.getSample(capture).orElseThrow();
            FRAMES.add(
                new Frame(
                    segment,
                    distance,
                    tagCount,
                    new double[] {
                      Math.abs(measurement.getX() - truth.getX()),
                      Math.abs(measurement.getY() - truth.getY())
                    }));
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
  void theRouteSeesTagsNearAndFar() {
    var near = frames(Segment.NEAR);
    var far = frames(Segment.FAR);
    assertTrue(near.size() > 20, "only " + near.size() + " near frames");
    assertTrue(far.size() > 20, "only " + far.size() + " far frames");
    for (var frame : near) {
      assertTrue(frame.distance() < NEAR_LIMIT, "a near frame at " + frame.distance() + " m");
    }
    for (var frame : far) {
      assertTrue(frame.distance() > FAR_LIMIT, "a far frame at " + frame.distance() + " m");
    }
  }

  @Test
  void theCameraLogsTheStdDevsTheEstimatorWasHanded() {
    assertEquals(LOGGED.size(), HANDED.size());
    for (int i = 0; i < HANDED.size(); i++) {
      assertArrayEquals(HANDED.get(i), LOGGED.get(i), "frame " + i);
    }
  }

  @Test
  void odometryDriftsEnoughInBothSegmentsForVisionToMatter() {
    for (var s : List.of(Segment.FAR, Segment.NEAR)) {
      var odometry = summary(ERRORS.get(s).odometry());
      assertTrue(odometry.p95() > MIN_ODOMETRY_DRIFT, s + " odometry " + odometry);
    }
  }

  @Test
  void scalingDoesNoWorseFarAway() {
    var scaledFar = summary(ERRORS.get(Segment.FAR).scaled());
    var fixedFar = summary(ERRORS.get(Segment.FAR).fixed());
    assertTrue(
        scaledFar.p95() <= fixedFar.p95(), "far: scaled " + scaledFar + "; fixed " + fixedFar);
  }

  @Test
  void scalingCostsAtMostTwoCentimetresUpClose() {
    var scaledNear = summary(ERRORS.get(Segment.NEAR).scaled());
    var fixedNear = summary(ERRORS.get(Segment.NEAR).fixed());
    assertTrue(
        scaledNear.median() <= fixedNear.median() + NEAR_MEDIAN_ALLOWANCE,
        "near: scaled " + scaledNear + "; fixed " + fixedNear);
  }

  private static List<Frame> frames(Segment s) {
    return FRAMES.stream().filter(f -> f.segment() == s).toList();
  }

  private static ErrorSummary summary(List<Double> errors) {
    return ErrorSummary.of(errors.stream().mapToDouble(Double::doubleValue).toArray());
  }

  // Each run's error per segment, and the sim's own k_xy under both tag-count exponents, so it can
  // be set against the 6328 starting point.
  private static void report() {
    for (var s : List.of(Segment.FAR, Segment.NEAR)) {
      var errors = ERRORS.get(s);
      System.out.printf(
          "%s: scaled %s%n  fixed %s%n  odometry only %s%n",
          s, summary(errors.scaled()), summary(errors.fixed()), summary(errors.odometry()));
    }
    System.out.printf(
        "Sim k_xy, median per-axis |residual| / (d^2 / n^p), and as a sigma, over %d frames:%n",
        FRAMES.size());
    var counts = FRAMES.stream().map(Frame::tagCount).distinct().sorted().toList();
    for (int power = 1; power <= 2; power++) {
      for (var count : counts) {
        printK(power, count + " tags", frames -> frames.tagCount() == count);
      }
      printK(power, "all", frames -> true);
    }
  }

  private static void printK(int power, String label, Predicate<Frame> which) {
    var ratios =
        FRAMES.stream()
            .filter(which)
            .flatMapToDouble(
                f -> {
                  double scale = f.distance() * f.distance() / Math.pow(f.tagCount(), power);
                  return Arrays.stream(f.axisResidual()).map(r -> r / scale);
                })
            .toArray();
    double median = ErrorSummary.of(ratios).median();
    System.out.printf(
        "  p=%d, %s, %d frames: %.4f m, sigma %.4f m%n",
        power, label, ratios.length / 2, median, median / HALF_NORMAL_MEDIAN);
  }
}
