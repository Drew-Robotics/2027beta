// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The real drive mechanism and estimator in the sim, the way Robot's loop runs them, checking how
// drive-to-pose is wired into the scheduler. The numbers are DriveToPoseTest's; this asserts
// loosely. The teleop binding below is the one a driver would hold a button for.
class DriveToPoseWiringTest {
  private static final double LOOP = 0.005;
  private static final Pose2d START = new Pose2d(-1, 0, Rotation2d.ZERO);
  // In the neutral zone, clear of the hubs and bumps. No turn: Phoenix's simulated Pigeon updates
  // on the wall clock, and this loop runs many times faster than that, so the yaw it reports here
  // is a fraction of a second stale. DriveToPoseTest turns the robot on a gyro-free plant.
  private static final Pose2d TARGET = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
  private static final double NEAR_METERS = 0.05;

  private static Scheduler scheduler;
  private static Drive drive;
  private static PoseEstimator estimator;
  private static MockTelemetryBackend backend;
  // A frozen estimate is one the controller can never close, which is how a timeout is reached.
  private static final AtomicReference<Pose2d> frozen = new AtomicReference<>();
  private static final List<SchedulerEvent> EVENTS = new ArrayList<>();

  @BeforeAll
  static void build() {
    HAL.initialize();
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);

    scheduler = Scheduler.createIndependentScheduler();
    scheduler.addEventListener(EVENTS::add);
    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            () -> frozen.get() != null ? frozen.get() : estimator.getEstimatedPose(),
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            scheduler);
    estimator =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            START,
            log.getTable("Drive"));
    drive.simulationStart();
    drive.setDefaultCommand(drive.idle());
  }

  @AfterAll
  static void close() {
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void reset() {
    scheduler.cancelAll();
    scheduler.getDefaultEventLoop().clear();
    frozen.set(null);
    // Stopped where it stands before being carried, so no wheel is still turning at the start.
    run(0.5);
    drive.placeInSim(START);
    estimator.resetPose(START);
    EVENTS.clear();
  }

  @Test
  void itDrivesToThePoseAndEndsThere() {
    var command = drive.driveToPose(() -> TARGET);
    scheduler.schedule(command);
    runWhile(() -> scheduler.isScheduledOrRunning(command), 6);

    assertTrue(completed(command), "Drive.DriveToPose did not complete: " + EVENTS);
    assertEquals("Drive.DriveToPose", command.name());
    assertFalse(
        drive.lastDriveToPoseTimedOut(),
        "it timed out with the estimate at "
            + estimator.getEstimatedPose()
            + ", heading error "
            + backend.getLastValue("/Drive/DriveToPose/HeadingError", Double.class)
            + " rad");
    assertNear(truePose(), TARGET);
    run(LOOP);
    assertIdle();
  }

  @Test
  void anEstimateItCanNeverCloseTimesOutAndReturnsNormally() {
    frozen.set(START);
    var command = drive.driveToPose(() -> TARGET);
    scheduler.schedule(command);
    runWhile(() -> scheduler.isScheduledOrRunning(command), 10);

    assertTrue(completed(command), "a timed-out drive-to-pose did not return normally: " + EVENTS);
    assertTrue(drive.lastDriveToPoseTimedOut(), "the timeout was not reported");
    assertEquals(true, backend.getLastValue("/Drive/DriveToPose/TimedOut", Boolean.class));
  }

  @Test
  void cancellingItStopsTheModulesAndTheDefaultCommandResumes() {
    var command = drive.driveToPose(() -> TARGET);
    scheduler.schedule(command);
    run(0.4);
    assertTrue(scheduler.isRunning(command), "it was not running when cancelled");

    scheduler.cancel(command);
    run(LOOP);

    assertIdle();
    assertStopped("the cancel left the modules driving");
  }

  // The temporary teleop binding the ticket asks for, driven headless: held, the robot goes to
  // the pose and stays there; released, the default command takes the drive back.
  @Test
  void aTeleopWhileTrueHoldsThePoseUntilReleased() {
    var pressed = new AtomicBoolean();
    new Trigger(scheduler, pressed::get).whileTrue(drive.holdPose(() -> TARGET));

    pressed.set(true);
    run(5);

    assertNear(truePose(), TARGET);
    assertEquals(
        List.of("Drive.HoldPose"),
        drive.getRunningCommands().stream().map(Command::name).toList(),
        "the pose was not still held after arriving");
    assertStopped("holding a settled pose still commanded motion");

    pressed.set(false);
    run(0.1);
    assertIdle();
  }

  private static void assertNear(Pose2d actual, Pose2d expected) {
    double distance = actual.getTranslation().getDistance(expected.getTranslation());
    double degrees = Math.abs(actual.getRotation().minus(expected.getRotation()).getDegrees());
    assertTrue(distance < NEAR_METERS, "ended " + distance + " m from " + expected);
    assertTrue(degrees < 2, "ended " + degrees + " degrees off " + expected);
  }

  private static void assertStopped(String message) {
    assertEquals(
        new ChassisVelocities(),
        backend
            .getLastValue(
                "/Drive/Chassis/DesiredVelocities", MockTelemetryBackend.LogStructValue.class)
            .value(),
        message);
  }

  private static void assertIdle() {
    assertEquals(
        List.of("Drive.Idle"),
        drive.getRunningCommands().stream().map(Command::name).toList(),
        "the default command did not take the drive back");
  }

  private static Pose2d truePose() {
    return drive.truePose().orElseThrow().toPose2d();
  }

  private static boolean completed(Command command) {
    return EVENTS.stream()
        .anyMatch(e -> e instanceof SchedulerEvent.Completed c && c.command().equals(command));
  }

  private static void runWhile(java.util.function.BooleanSupplier condition, double maxSeconds) {
    int loops = (int) Math.round(maxSeconds / LOOP);
    for (int i = 0; i < loops && condition.getAsBoolean(); i++) {
      step();
    }
  }

  private static void run(double seconds) {
    int loops = (int) Math.round(seconds / LOOP);
    for (int i = 0; i < loops; i++) {
      step();
    }
  }

  // Robot.robotPeriodic's order, then simulationPeriodic's.
  private static void step() {
    drive.updateSteerSeeds();
    drive.updateYawRateHistory();
    drive.log();
    estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    scheduler.run();
    drive.updateSim();
    SimHooks.stepTiming(LOOP);
  }
}
