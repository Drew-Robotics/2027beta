// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

class HolonomicPathFollowerTest {
  private static final double TOLERANCE = 1e-9;
  private static final double SPEED = 1.0;
  private static final double LENGTH = 2.0;

  private static final double PAUSE_ABOVE = 0.25;
  private static final double PAUSE_AFTER = 0.1;
  private static final double RESUME_BELOW = 0.10;
  private static final double PAUSE_CAP = 2.0;
  // Along a 1 m/s path, half a second from a standstill back to full rate.
  private static final double RAMP = 2.0;
  private static final HolonomicPathFollower.Config CONFIG =
      new HolonomicPathFollower.Config(
          5.0,
          5.0,
          5.0,
          Meters.of(0.05),
          Degrees.of(2),
          Seconds.of(1),
          new HolonomicPathFollower.Pause(
              Meters.of(PAUSE_ABOVE),
              Seconds.of(PAUSE_AFTER),
              Meters.of(RESUME_BELOW),
              Seconds.of(PAUSE_CAP),
              MetersPerSecondPerSecond.of(RAMP)));
  private static final Translation2d WHEEL_PUSH = new Translation2d(12, -3);

  private MockTelemetryBackend backend;
  private TelemetryTable log;
  private Pose2d pose = Pose2d.ZERO;
  private ChassisVelocities velocity = new ChassisVelocities();
  private double now;

  @BeforeEach
  void setUp() {
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    backend = new MockTelemetryBackend();
    log = new TelemetryTable(backend);
    // The mock backend retains what it is handed and HolonomicSample's fields are public, so
    // every setpoint write warns here. The robot's backends serialise on the spot and do not.
    TelemetryRegistry.setReportWarning((path, message) -> {});
  }

  @AfterEach
  void tearDown() {
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
  }

  // Straight along +x at a constant speed, with the robot facing whichever way the caller asks —
  // which is what lets one path test both the correction and the frame the errors are reported in.
  private static HolonomicTrajectory straightAlongX(Rotation2d heading) {
    return new HolonomicTrajectory(
        List.of(
            new HolonomicSample(
                0,
                new Pose2d(0, 0, heading),
                new ChassisVelocities(SPEED, 0, 0),
                new ChassisAccelerations()),
            new HolonomicSample(
                LENGTH / SPEED,
                new Pose2d(LENGTH, 0, heading),
                new ChassisVelocities(SPEED, 0, 0),
                new ChassisAccelerations())));
  }

  private HolonomicPathFollower follower(HolonomicTrajectory trajectory) {
    return follower(trajectory, CONFIG);
  }

  private HolonomicPathFollower follower(
      HolonomicTrajectory trajectory, HolonomicPathFollower.Config config) {
    var push = new Translation2d[] {WHEEL_PUSH, WHEEL_PUSH, WHEEL_PUSH, WHEEL_PUSH};
    var forces =
        new WheelForces(
            new double[] {0, trajectory.duration()}, new Translation2d[][] {push, push});
    return new HolonomicPathFollower(
        new PlannedPath(trajectory, forces), () -> pose, () -> velocity, () -> now, config, log);
  }

  // Half a metre to the side of a path that has not moved, at every step from zero to the time.
  private HolonomicPathFollower pausedAt(double seconds) {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(0, 0.5, Rotation2d.ZERO);
    for (now = 0; now <= seconds + 1e-9; now += 0.05) {
      pose = new Pose2d(Math.min(now, seconds) * SPEED, 0.5, Rotation2d.ZERO);
      follower.nextFieldRelativeVelocities();
    }
    now -= 0.05;
    assertTrue(follower.isPaused(), "half a metre off the path for its whole debounce");
    return follower;
  }

  private boolean pausedLogged() {
    return backend.getLastValue("/Paused", Boolean.class);
  }

  @Test
  void aRobotSittingOnThePathIsHandedTheSamplesOwnVelocity() {
    pose = new Pose2d(0, 0, Rotation2d.ZERO);

    var velocities = follower(straightAlongX(Rotation2d.ZERO)).nextFieldRelativeVelocities();

    assertEquals(SPEED, velocities.vx, TOLERANCE);
    assertEquals(0, velocities.vy, TOLERANCE);
    assertEquals(0, velocities.omega, TOLERANCE);
  }

  // Field-relative, and the assertion is that the correction points at the path in field terms
  // rather than in the robot's. A robot facing +y that is a metre to the field's left needs -y.
  @Test
  void theCorrectionIsInFieldTermsRatherThanTheRobots() {
    pose = new Pose2d(0, 0.1, Rotation2d.CCW_PI_2);

    var velocities = follower(straightAlongX(Rotation2d.CCW_PI_2)).nextFieldRelativeVelocities();

    assertEquals(SPEED, velocities.vx, TOLERANCE);
    assertEquals(-0.5, velocities.vy, TOLERANCE);
  }

  @Test
  void poseErrorIsReportedAlongAndAcrossTheTrackRatherThanInXAndY() {
    // Behind the sample in field +x, with the robot facing field +y: that is a whole rotation
    // away from being a lag, and x/y error alone cannot say so.
    pose = new Pose2d(-0.3, 0, Rotation2d.CCW_PI_2);

    follower(straightAlongX(Rotation2d.CCW_PI_2)).nextFieldRelativeVelocities();

    assertEquals(0, backend.getLastValue("/AlongTrackError", Double.class), TOLERANCE);
    assertEquals(-0.3, backend.getLastValue("/CrossTrackError", Double.class), TOLERANCE);
  }

  @Test
  void aPathWhoseClockRanOutSomewhereElseIsNotDone() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(0.5, 0, Rotation2d.ZERO);

    now = LENGTH / SPEED + 0.5;

    assertFalse(follower.isFinished(), "a robot half a path short of the end reported done");

    pose = new Pose2d(LENGTH, 0, Rotation2d.ZERO);
    assertTrue(follower.isFinished(), "a robot at the end of a finished path did not report done");
  }

  @Test
  void aPathThatHasNotRunItsDurationIsNotDoneEvenSittingOnTheEndPose() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(LENGTH, 0, Rotation2d.ZERO);

    assertFalse(follower.isFinished(), "a path reported done before it had run");
  }

  @Test
  void aPathThatRunsOutItsMarginUnfinishedTimesOut() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(LENGTH - 0.2, 0, Rotation2d.ZERO);
    now = LENGTH / SPEED + CONFIG.timeoutMargin().in(Seconds) - 0.01;
    assertFalse(follower.isFinished(), "timed out before its margin was up");

    now += 0.02;

    assertTrue(follower.isFinished(), "a path past its margin was still running");
    assertTrue(follower.timedOut(), "a path that gave up short did not say it timed out");
  }

  @Test
  void aPathThatReachesItsEndHasNotTimedOut() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(LENGTH, 0, Rotation2d.ZERO);
    now = LENGTH / SPEED + 5;

    assertTrue(follower.isFinished());
    assertFalse(follower.timedOut());
  }

  @Test
  void anErrorShorterThanTheDebounceDoesNotPause() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(0, 0.5, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    now = 0.05;
    pose = new Pose2d(0.05, 0, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    now = 0.10;
    pose = new Pose2d(0.10, 0.5, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    now = 0.15;
    pose = new Pose2d(0.15, 0.5, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();

    assertFalse(follower.isPaused(), "paused on an error only 0.05 s old");
    assertFalse(pausedLogged());
    assertEquals(0.15, follower.setpointSeconds(), TOLERANCE);
  }

  @Test
  void theTrackingErrorIsTheDistanceFromTheSampleWhateverItsDirection() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = new Pose2d(-0.3, 0.4, Rotation2d.ZERO);

    follower.nextFieldRelativeVelocities();

    assertEquals(0.5, backend.getLastValue("/TrackingError", Double.class), TOLERANCE);
  }

  @Test
  void aRobotPinnedHeadOnPausesAsWellAsOneKnockedSideways() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = Pose2d.ZERO;
    for (now = 0; now <= 0.5; now += 0.05) {
      follower.nextFieldRelativeVelocities();
    }

    assertTrue(follower.isPaused(), "a robot standing still half a metre behind did not pause");
  }

  @Test
  void oncePausedTheSetpointStaysWhereThePauseBegan() {
    var follower = pausedAt(0.1);
    double frozen = follower.setpointSeconds();

    now = 1.5;
    follower.nextFieldRelativeVelocities();

    assertEquals(frozen, follower.setpointSeconds(), TOLERANCE);
    assertTrue(pausedLogged());
    assertEquals(frozen, backend.getLastValue("/PathSeconds", Double.class), TOLERANCE);
    assertEquals(1.4, backend.getLastValue("/PausedSeconds", Double.class), 1e-6);
  }

  @Test
  void theClockResumesOnlyOnceTheRobotIsBackWithinTheResumeDistance() {
    var follower = pausedAt(0.1);
    double frozen = follower.setpointSeconds();
    var sample = new Pose2d(frozen * SPEED, 0, Rotation2d.ZERO);

    now = 0.5;
    pose = new Pose2d(sample.getX(), 0.15, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    assertTrue(follower.isPaused(), "resumed between the two thresholds");

    now = 0.6;
    pose = new Pose2d(sample.getX(), 0.05, Rotation2d.ZERO);
    velocity = new ChassisVelocities(SPEED, 0, 0);
    follower.nextFieldRelativeVelocities();
    assertFalse(follower.isPaused(), "still paused within the resume distance");
    assertEquals(1, follower.clockRate(), TOLERANCE, "a robot already at speed was ramped");

    now = 0.7;
    follower.nextFieldRelativeVelocities();
    assertEquals(frozen + 0.1, follower.setpointSeconds(), 1e-6);
  }

  @Test
  void whilePausedOnlyTheCorrectionIsCommanded() {
    var moving =
        new HolonomicTrajectory(
            List.of(
                new HolonomicSample(
                    0,
                    Pose2d.ZERO,
                    new ChassisVelocities(1, 0, 0.5),
                    new ChassisAccelerations(2.5, 0, 0.75)),
                new HolonomicSample(
                    2,
                    new Pose2d(7, 0, Rotation2d.fromRadians(2.5)),
                    new ChassisVelocities(6, 0, 2),
                    new ChassisAccelerations(2.5, 0, 0.75))));
    var follower = follower(moving);
    pose = new Pose2d(0, 0.5, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    now = 0.1;
    follower.nextFieldRelativeVelocities();
    assertTrue(follower.isPaused());

    // The sample frozen at 0.1 s, integrated from the first: x = vt + at^2/2, the same for heading.
    var frozen = new Pose2d(0.1125, 0, Rotation2d.fromRadians(0.05375));
    now = 0.2;
    pose = new Pose2d(frozen.getX() - 0.1, 0.2, frozen.getRotation());
    var velocities = follower.nextFieldRelativeVelocities();

    assertEquals(0.5, velocities.vx, TOLERANCE);
    assertEquals(-1.0, velocities.vy, TOLERANCE);
    assertEquals(0, velocities.omega, TOLERANCE);
    assertEquals(0, follower.currentAcceleration().ax, TOLERANCE);
    assertEquals(0, follower.currentAcceleration().alpha, TOLERANCE);
    for (int module = 0; module < 4; module++) {
      assertEquals(Translation2d.ZERO, follower.currentWheelForce(module));
    }
  }

  @Test
  void aRunningPathHandsOnThePlannedWheelForce() {
    var follower = follower(straightAlongX(Rotation2d.ZERO));
    pose = Pose2d.ZERO;

    follower.nextFieldRelativeVelocities();

    assertEquals(WHEEL_PUSH, follower.currentWheelForce(2));
  }

  @Test
  void aPauseLongerThanTheCapEndsThePathAsTimedOut() {
    var follower = pausedAt(0.1);

    now = 0.1 + PAUSE_CAP - 0.05;
    follower.nextFieldRelativeVelocities();
    assertFalse(follower.isFinished(), "gave up before the cap");

    now = 0.1 + PAUSE_CAP + 0.01;
    follower.nextFieldRelativeVelocities();
    assertTrue(follower.isPaused(), "the cap restarted the clock");
    assertTrue(follower.isFinished(), "a pause past the cap did not end the path");
    assertTrue(follower.timedOut());
  }

  @Test
  void pausedTimeDoesNotCountTowardThePathsDeadline() {
    var follower =
        follower(
            straightAlongX(Rotation2d.ZERO),
            CONFIG.withPause(
                new HolonomicPathFollower.Pause(
                    Meters.of(PAUSE_ABOVE),
                    Seconds.of(PAUSE_AFTER),
                    Meters.of(RESUME_BELOW),
                    Seconds.of(100),
                    MetersPerSecondPerSecond.of(RAMP))));
    pose = new Pose2d(0, 0.5, Rotation2d.ZERO);
    follower.nextFieldRelativeVelocities();
    now = 0.1;
    follower.nextFieldRelativeVelocities();

    now = LENGTH / SPEED + CONFIG.timeoutMargin().in(Seconds) + 1;
    follower.nextFieldRelativeVelocities();

    assertFalse(follower.isFinished(), "a paused path ran its deadline out on the wall clock");
  }

  @Test
  void aPauseThatNeverTripsLeavesThePathOnTheWallClock() {
    var follower =
        follower(
            straightAlongX(Rotation2d.ZERO), CONFIG.withPause(HolonomicPathFollower.Pause.NEVER));
    pose = new Pose2d(0, 5, Rotation2d.ZERO);
    for (now = 0; now <= 1.0; now += 0.05) {
      follower.nextFieldRelativeVelocities();
    }

    assertFalse(follower.isPaused());
    assertEquals(now - 0.05, follower.setpointSeconds(), 1e-6);
  }

  @Test
  void theAccelerationHandedOnIsTheSamplesOwnRatherThanADerivative() {
    var accelerating =
        new HolonomicTrajectory(
            List.of(
                new HolonomicSample(
                    0,
                    Pose2d.ZERO,
                    new ChassisVelocities(),
                    new ChassisAccelerations(2.5, 0, 0.75)),
                new HolonomicSample(
                    1,
                    new Pose2d(1.25, 0, Rotation2d.ZERO),
                    new ChassisVelocities(2.5, 0, 0.75),
                    new ChassisAccelerations(2.5, 0, 0.75))));
    var follower = follower(accelerating);

    follower.nextFieldRelativeVelocities();

    assertEquals(2.5, follower.currentAcceleration().ax, TOLERANCE);
    assertEquals(0.75, follower.currentAcceleration().alpha, TOLERANCE);
  }

  // Resumed from a standstill, with the robot kept on the setpoint it was last handed. The planned
  // path is straight at a constant speed, so all of the acceleration is the ramp's own.
  @Test
  void afterAResumeTheClockRateRisesToOneAndTheFeedforwardRisesWithIt() {
    var follower = pausedAt(0.1);
    pose = new Pose2d(follower.setpointSeconds() * SPEED, 0, Rotation2d.ZERO);
    var rates = new ArrayList<Double>();
    double fullRateAt = Double.NaN;
    for (double resumed = 0; resumed < 1.0; resumed += 0.02) {
      now += 0.02;
      var velocities = follower.nextFieldRelativeVelocities();
      assertFalse(follower.isPaused());
      double rate = follower.clockRate();
      double correction = CONFIG.xKp() * (follower.setpointSeconds() * SPEED - pose.getX());
      assertEquals(rate * SPEED, velocities.vx - correction, TOLERANCE, "feedforward at " + now);
      if (rate < 1) {
        assertEquals(RAMP, follower.currentAcceleration().ax, TOLERANCE);
        assertEquals(Translation2d.ZERO, follower.currentWheelForce(0));
      } else {
        assertEquals(0, follower.currentAcceleration().ax, TOLERANCE);
        assertEquals(WHEEL_PUSH, follower.currentWheelForce(0));
        if (Double.isNaN(fullRateAt)) {
          fullRateAt = resumed;
        }
      }
      rates.add(rate);
      pose = new Pose2d(follower.setpointSeconds() * SPEED, 0, Rotation2d.ZERO);
    }

    assertEquals(0, rates.getFirst(), TOLERANCE, "a robot at a standstill resumed above rate 0");
    for (int i = 1; i < rates.size(); i++) {
      assertTrue(rates.get(i) >= rates.get(i - 1), "the rate fell at step " + i);
      if (rates.get(i - 1) == 1) {
        assertEquals(1, rates.get(i), "the rate left 1 at step " + i);
      }
    }
    assertEquals(0.5, fullRateAt, 0.03, "1 m/s at 2 m/s^2 is half a second of ramp");
  }

  @Test
  void aRobotResumingAtHalfThePathsSpeedResumesAtHalfRate() {
    var follower = pausedAt(0.1);
    now += 0.05;
    pose = new Pose2d(follower.setpointSeconds() * SPEED, 0, Rotation2d.ZERO);
    velocity = new ChassisVelocities(0.5 * SPEED, 0.4, 0);

    follower.nextFieldRelativeVelocities();

    assertFalse(follower.isPaused());
    assertEquals(0.5, follower.clockRate(), TOLERANCE);
  }

  @Test
  void aResumeOntoANearlyStoppedSampleGoesStraightToFullRate() {
    var standing =
        new HolonomicTrajectory(
            List.of(
                new HolonomicSample(
                    0, Pose2d.ZERO, new ChassisVelocities(), new ChassisAccelerations()),
                new HolonomicSample(
                    2, Pose2d.ZERO, new ChassisVelocities(), new ChassisAccelerations())));
    var follower = follower(standing);
    pose = new Pose2d(0, 0.5, Rotation2d.ZERO);
    for (now = 0; now <= 0.2; now += 0.05) {
      follower.nextFieldRelativeVelocities();
    }
    assertTrue(follower.isPaused());

    pose = Pose2d.ZERO;
    follower.nextFieldRelativeVelocities();

    assertFalse(follower.isPaused());
    assertEquals(1, follower.clockRate(), TOLERANCE);
  }
}
