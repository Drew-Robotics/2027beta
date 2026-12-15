// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// Two estimators fed identical odometry on a clock the test owns: one hears vision in capture
// order, the other in the order a slow camera delivers it.
class VisionReplayTest {
  private static final double PERIOD = 0.005;
  private static final double TOLERANCE = 1e-9;
  private static final Matrix<N4, N1> STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.1, 0.2);

  private static final Translation2d[] MODULES = {
    new Translation2d(0.3, 0.3),
    new Translation2d(0.3, -0.3),
    new Translation2d(-0.3, 0.3),
    new Translation2d(-0.3, -0.3)
  };
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULES);

  private MockTelemetryBackend backend;
  private double now;
  private int step;
  private PoseEstimator inOrder;
  private PoseEstimator outOfOrder;

  private record Frame(double capture, Pose3d pose, Matrix<N4, N1> stdDevs) {}

  @BeforeEach
  void build() {
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    backend = new MockTelemetryBackend();
    inOrder = estimator(new TelemetryTable(new MockTelemetryBackend()));
    outOfOrder = estimator(new TelemetryTable(backend));
  }

  @AfterEach
  void clearRegistry() {
    TelemetryRegistry.reset();
    backend.close();
  }

  @Test
  void twoMeasurementsArrivingBackwardsLandWhereTheyWouldHaveInOrder() {
    driveUntil(1.10);
    var a = frame(1.00, 0.30, 0.10, 2);
    var b = frame(1.02, 0.45, -0.05, -3);

    deliver(inOrder, a, b);
    deliver(outOfOrder, b, a);

    assertSameHistory(0.90, 1.10);
  }

  @Test
  void interleavedCamerasAcrossLoopsLandWhereTheyWouldHaveInOrder() {
    driveUntil(1.20);
    var front1 = frame(1.000, 0.30, 0.10, 2);
    var back1 = frame(1.010, 0.25, 0.20, -1);
    var front2 = frame(1.033, 0.50, 0.00, 4);
    var back2 = frame(1.045, 0.40, -0.10, 0);
    var front3 = frame(1.066, 0.60, 0.05, -2);

    deliver(inOrder, front1, back1, front2, back2, front3);
    // Front drained before back within a loop, and a slow back frame landing a loop later.
    deliver(outOfOrder, front1, front2, back1, front3, back2);

    assertSameHistory(0.90, 1.20);
    assertEquals(2L, backend.getLastValue("/Vision/Replays", Long.class));
  }

  @Test
  void aMeasurementOlderThanTheBufferIsStillDropped() {
    driveUntil(3.00);
    var before = outOfOrder.getEstimatedPose3d();

    deliver(outOfOrder, frame(1.00, 5.0, 5.0, 45));

    assertEquals(before, outOfOrder.getEstimatedPose3d());
  }

  @Test
  void theReplayWindowNeverHoldsAnythingOlderThanTheBuffer() {
    driveUntil(1.10);
    deliver(outOfOrder, frame(1.00, 0.30, 0.10, 2), frame(1.05, 0.30, 0.10, 2));
    assertEquals(2, outOfOrder.replayWindow().length);

    driveUntil(2.52);
    deliver(outOfOrder, frame(2.50, 0.30, 0.10, 2));

    for (double timestamp : outOfOrder.replayWindow()) {
      assertTrue(timestamp >= now - 1.5, "kept a measurement from " + timestamp + " at " + now);
    }
    assertEquals(2, outOfOrder.replayWindow().length);
  }

  @Test
  void theOrderMattersWithoutTheReplay() {
    // Guards the other tests against measurements too weak to move the estimate.
    driveUntil(1.10);
    var a = frame(1.00, 0.30, 0.10, 2);
    var b = frame(1.02, 0.45, -0.05, -3);

    deliver(inOrder, a);
    deliver(outOfOrder, b);

    assertNotEquals(
        inOrder.getEstimatedPose3d().getX(), outOfOrder.getEstimatedPose3d().getX(), 1e-3);
  }

  private PoseEstimator estimator(TelemetryTable log) {
    return new PoseEstimator(
        kinematics, Rotation3d.ZERO, positions(0), Pose2d.ZERO, log, () -> now, true);
  }

  // A gentle arc, so a correction in any axis carries forward differently through the replay.
  private void driveUntil(double until) {
    while (now + PERIOD <= until + 1e-12) {
      step++;
      now = step * PERIOD;
      var heading = new Rotation3d(Rotation2d.fromRadians(0.2 * now));
      inOrder.odometryUpdate(heading, positions(now));
      outOfOrder.odometryUpdate(heading, positions(now));
    }
  }

  private static SwerveModulePosition[] positions(double t) {
    var positions = new SwerveModulePosition[MODULES.length];
    for (int i = 0; i < MODULES.length; i++) {
      positions[i] = new SwerveModulePosition((0.5 + 0.02 * i) * t, Rotation2d.fromDegrees(10));
    }
    return positions;
  }

  private static Frame frame(double capture, double x, double y, double degrees) {
    return new Frame(
        capture, new Pose3d(new Pose2d(x, y, Rotation2d.fromDegrees(degrees))), STD_DEVS);
  }

  private static void deliver(PoseEstimator estimator, Frame... frames) {
    for (var frame : frames) {
      estimator.visionUpdate(frame.pose(), frame.capture(), frame.stdDevs());
    }
  }

  private void assertSameHistory(double from, double to) {
    assertSamePose(inOrder.getEstimatedPose3d(), outOfOrder.getEstimatedPose3d(), "now");
    int samples = (int) Math.round((to - from) / PERIOD);
    for (int i = 0; i <= samples; i++) {
      double t = from + i * PERIOD;
      assertSamePose(
          inOrder.sampleAt(t).orElseThrow(), outOfOrder.sampleAt(t).orElseThrow(), "at " + t);
    }
  }

  private static void assertSamePose(Pose3d expected, Pose3d actual, String when) {
    assertEquals(expected.getX(), actual.getX(), TOLERANCE, when + ", in x");
    assertEquals(expected.getY(), actual.getY(), TOLERANCE, when + ", in y");
    assertEquals(expected.getZ(), actual.getZ(), TOLERANCE, when + ", in z");
    assertEquals(
        0, actual.getRotation().relativeTo(expected.getRotation()).getAngle(), TOLERANCE, when);
  }
}
