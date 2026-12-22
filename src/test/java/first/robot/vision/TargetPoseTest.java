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
import java.util.Set;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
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
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The red hub stands 10 cm and 3 degrees off the layout, and everything else where it should be.
// From midfield the front camera sees the red hub and the back one the blue.
@ResourceLock("timing")
class TargetPoseTest {
  private static final double LOOP = 0.005;
  private static final Set<Integer> RED_HUB = Set.of(2, 3, 4, 5, 8, 9, 10, 11);
  // Behind the red alliance wall, out of either camera's view.
  private static final Set<Integer> OUT_OF_VIEW = Set.of(13, 14);
  private static final Pose3d HUB = new Pose3d(-3.645, 0, 0, Rotation3d.ZERO);
  private static final Pose3d MOVED_HUB =
      HUB.plus(new Transform3d(0, 0.10, 0, new Rotation3d(0, 0, Math.toRadians(3))));
  private static final Pose2d START = new Pose2d(-0.3, 0.3, Rotation2d.PI);
  private static final Pose2d GOAL = new Pose2d(-1.3, 0, Rotation2d.PI);

  private static MockTelemetryBackend backend;
  private static Scheduler scheduler;
  private static Drive drive;
  private static PoseEstimator estimator;
  private static Vision vision;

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
    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            () -> estimator.getEstimatedPose(),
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
    vision =
        new Vision(
            VisionConstants.VISION.withSimSeed(8852),
            estimator,
            drive,
            log.getTable("Vision"),
            log.getTable("Sim"));
    var layout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    for (int id : RED_HUB) {
      var onHub = new Transform3d(HUB, layout.getTagPose(id).orElseThrow());
      vision.moveTagInSim(id, MOVED_HUB.plus(onHub));
    }
    drive.simulationStart();
    drive.setDefaultCommand(drive.idle());
  }

  @AfterAll
  static void close() {
    vision.close();
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void reset() {
    scheduler.cancelAll();
    run(0.5, null);
    drive.placeInSim(START);
    estimator.resetPose(START);
    // Past the hold, so nothing a test saw reaches the next.
    run(0.5, null);
  }

  @Test
  void itMovesWithTheStructureAndTheFieldPoseDoesNot() {
    run(2, RED_HUB);

    double byTarget = missAgainstHub(vision.poseAgainst(RED_HUB));
    double byField = missAgainstHub(estimator.getEstimatedPose());
    assertTrue(byTarget < 0.03, "the target pose was " + byTarget + " m off the hub");
    assertTrue(byField > 0.04, "the field pose was only " + byField + " m off, so proves nothing");
    assertEquals(true, inUse());
  }

  @Test
  void drivingByItEndsLinedUpWithTheStructure() {
    var command = drive.driveToPose(() -> GOAL, () -> vision.poseAgainst(RED_HUB));
    scheduler.schedule(command);
    for (int i = 0; i < 6 / LOOP && scheduler.isScheduledOrRunning(command); i++) {
      step(null);
    }

    assertFalse(scheduler.isScheduledOrRunning(command), "it never ended");
    assertFalse(drive.lastDriveToPoseTimedOut(), "it timed out");
    var wanted = GOAL.relativeTo(HUB.toPose2d());
    var ended = truePose().relativeTo(MOVED_HUB.toPose2d());
    double metres = ended.getTranslation().getDistance(wanted.getTranslation());
    double degrees = Math.abs(ended.getRotation().minus(wanted.getRotation()).getDegrees());
    assertTrue(metres < 0.03, "ended " + metres + " m from the goal against the hub");
    assertTrue(degrees < 1, "ended " + degrees + " degrees off the hub");
  }

  @Test
  void withNoneOfItsTagsInViewItIsTheFieldPose() {
    run(1, OUT_OF_VIEW);

    assertEquals(estimator.getEstimatedPose(), vision.poseAgainst(OUT_OF_VIEW));
    assertEquals(false, inUse());
  }

  @Test
  void aFieldResetDropsIt() {
    run(1, RED_HUB);
    assertEquals(true, inUse());

    var elsewhere = new Pose2d(2, 1, Rotation2d.ZERO);
    estimator.resetPose(elsewhere);

    assertEquals(estimator.getEstimatedPose(), vision.poseAgainst(RED_HUB));
  }

  @Test
  void onceNothingAsksItStartsAgain() {
    run(1, RED_HUB);
    run(2 * LOOP, null);

    assertEquals(estimator.getEstimatedPose(), vision.poseAgainst(RED_HUB));
  }

  private static double missAgainstHub(Pose2d believed) {
    return believed
        .relativeTo(HUB.toPose2d())
        .getTranslation()
        .getDistance(truePose().relativeTo(MOVED_HUB.toPose2d()).getTranslation());
  }

  private static boolean inUse() {
    return backend.getLastValue("/Vision/Target/InUse", Boolean.class);
  }

  private static Pose2d truePose() {
    return drive.truePose().orElseThrow().toPose2d();
  }

  private static void run(double seconds, Set<Integer> asking) {
    for (int i = 0; i < Math.round(seconds / LOOP); i++) {
      step(asking);
    }
  }

  // Robot.robotPeriodic's order, then simulationPeriodic's.
  private static void step(Set<Integer> asking) {
    drive.updateSteerSeeds();
    drive.updateYawRateHistory();
    drive.log();
    estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    vision.periodic();
    scheduler.run();
    if (asking != null) {
      vision.poseAgainst(asking);
    }
    vision.updateSim();
    drive.updateSim();
    SimHooks.stepTiming(LOOP);
  }
}
