// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.Constants;
import first.robot.DriveConstants;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The real drive mechanism on the ADR 0016 plant at its own centre of mass, so wheels slip. The
// plant's modules are identical, so pure translation never yaws by itself, and the disturbance is
// a shove on one corner.
//
// The gyro the hold reads is the true heading drifting at GYRO_SIM_DRIFT, as Drive.updateSim
// writes it, rather than the Pigeon's own sim: that publishes on the wall clock, and a test
// running faster than real time reads it a different number of loops late on every run.
class HeadingHoldSimTest {
  private static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  // Field centre is open floor for metres in every direction.
  private static final Pose2d START = new Pose2d(0, 0, Rotation2d.fromDegrees(30));
  private static final double SPEED = 1.5;
  // One lap of a 1.2 m circle every five seconds: the strafe sweeps every direction and never
  // passes through zero, which would clear the hold.
  private static final double LAP = 5;
  private static final double PATTERN = 10;

  private static final double SHOVE_AT = 4;
  private static final double SHOVE_NEWTONS = 900;
  private static final double SHOVE_SECONDS = 0.1;
  // Robot-relative: the front-left bumper corner.
  private static final Translation2d SHOVE_POINT = new Translation2d(0.45, 0.45);
  private static final double SETTLE = 0.5;
  private static final double TOLERANCE_DEGREES = 2;

  // What the hold cannot remove: it keeps the gyro's heading, and the gyro wanders.
  private static final double DRIFT_BUDGET_DEGREES =
      DriveConstants.GYRO_SIM_DRIFT.in(DegreesPerSecond) * PATTERN;

  private static Drive drive;
  private static MockTelemetryBackend backend;

  private double now;
  private double driftRadians;
  private double yawRate;

  @BeforeAll
  static void buildDrive() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    drive.simulationStart();
  }

  @AfterAll
  static void close() {
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void placeAtCentre() {
    drive.placeInSim(START);
    // Ten still loops so the gyro reads where the robot was put.
    for (int i = 0; i < 10; i++) {
      drive.stopModules();
      step();
    }
    now = 0;
    driftRadians = 0;
    yawRate = 0;
  }

  @Test
  void aStrafeHoldsItsHeadingThroughAShove() {
    var hold = new HeadingHold();
    var run = strafe(velocities -> holding(hold, velocities));

    assertTrue(DRIFT_BUDGET_DEGREES < 0.5, "drift budget " + DRIFT_BUDGET_DEGREES + " degrees");
    assertTrue(run.shoveDegrees > 1, "the shove turned the robot only " + run.shoveDegrees);
    assertTrue(
        run.worstOutsideShoveDegrees <= TOLERANCE_DEGREES,
        "the held robot was "
            + run.worstOutsideShoveDegrees
            + " degrees off its captured heading outside the shove");
  }

  @Test
  void withoutTheHoldTheSameShoveLeavesItTurned() {
    var run =
        strafe(
            velocities -> drive.setOpenLoopVelocities(velocities.toRobotRelative(driverHeading())));

    assertTrue(
        Math.abs(run.endDegrees) > TOLERANCE_DEGREES,
        "an unheld robot ended only " + run.endDegrees + " degrees off");
  }

  // Full right stick while translating, then released: the robot coasts out of the spin and the
  // hold catches it without hauling it back past where it stops.
  @Test
  void aReleasedSpinSettlesWithoutSwingingBack() {
    var hold = new HeadingHold();
    double spin = DriveConstants.DRIVER_MAX_ANGULAR_VELOCITY.in(RadiansPerSecond);
    double release = 1.5;
    double end = release + 2;
    double turned = 0;
    double rateAtRelease = 0;
    var afterRelease = new double[(int) Math.round((end - release) / LOOP)];
    int samples = 0;
    while (now < end) {
      var translation = circle(0.6);
      boolean spinning = now < release;
      holding(hold, new ChassisVelocities(translation.vx, translation.vy, spinning ? spin : 0));
      var before = trueHeading();
      step();
      turned += trueHeading().minus(before).getDegrees();
      if (spinning) {
        rateAtRelease = yawRate;
      } else if (samples < afterRelease.length) {
        afterRelease[samples++] = turned;
      }
    }

    double settled = afterRelease[samples - 1];
    double overshoot = 0;
    double worstLate = 0;
    for (int i = 0; i < samples; i++) {
      overshoot = Math.max(overshoot, afterRelease[i] - settled);
      if ((i + 1) * LOOP > SETTLE) {
        worstLate = Math.max(worstLate, Math.abs(afterRelease[i] - settled));
      }
    }
    assertTrue(rateAtRelease > spin / 2, "spinning at only " + rateAtRelease + " rad/s");
    assertTrue(hold.isActive(), "the hold never caught the robot");
    assertTrue(overshoot <= 3, "overshot its settled heading by " + overshoot + " degrees");
    assertTrue(worstLate <= 1, "still " + worstLate + " degrees from settled after half a second");
  }

  private record Run(double shoveDegrees, double worstOutsideShoveDegrees, double endDegrees) {}

  private Run strafe(Consumer<ChassisVelocities> loop) {
    var reference = trueHeading();
    double worstOutside = 0;
    double worstInShove = 0;
    double error = 0;
    boolean shoved = false;
    while (now < PATTERN) {
      if (!shoved && now >= SHOVE_AT) {
        // Across the robot, so on the front-left corner it is a CCW twist as well as a push.
        var across = new Translation2d(0, SHOVE_NEWTONS).rotateBy(trueHeading());
        drive.shoveInSim(across.getX(), across.getY(), SHOVE_POINT, Seconds.of(SHOVE_SECONDS));
        shoved = true;
      }
      loop.accept(circle(SPEED));
      step();
      error = trueHeading().minus(reference).getDegrees();
      boolean inShove = now >= SHOVE_AT && now < SHOVE_AT + SETTLE;
      if (inShove) {
        worstInShove = Math.max(worstInShove, Math.abs(error));
      } else {
        worstOutside = Math.max(worstOutside, Math.abs(error));
      }
    }
    return new Run(worstInShove, worstOutside, error);
  }

  private ChassisVelocities circle(double speed) {
    double angle = 2 * Math.PI * now / LAP;
    return new ChassisVelocities(speed * Math.cos(angle), speed * Math.sin(angle), 0);
  }

  private void step() {
    var before = trueHeading();
    drive.updateSim();
    SimHooks.stepTiming(LOOP);
    now += LOOP;
    yawRate = trueHeading().minus(before).getRadians() / LOOP;
    driftRadians += DriveConstants.GYRO_SIM_DRIFT.in(RadiansPerSecond) * LOOP;
  }

  private void holding(HeadingHold hold, ChassisVelocities velocities) {
    drive.driveHoldingHeading(hold, velocities, driverHeading(), gyroYaw(), yawRate);
  }

  private Rotation2d gyroYaw() {
    return trueHeading().plus(Rotation2d.fromRadians(driftRadians));
  }

  // Seeded at the start, so the driver's heading is the gyro's.
  private Rotation2d driverHeading() {
    return gyroYaw();
  }

  private static Rotation2d trueHeading() {
    return drive.truePose().orElseThrow().toPose2d().getRotation();
  }
}
