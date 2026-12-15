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
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The robot parked where both cameras see tags, then picked up and set down somewhere else, the
// way an autonomous start places it, while frames of the old spot are still in flight.
@ResourceLock("timing")
class VisionResetTest {
  private static final double LOOP = 0.005;
  private static final Pose2d BEFORE = new Pose2d(0, 0, Rotation2d.PI);
  private static final Pose2d AFTER = new Pose2d(1.5, 1.5, Rotation2d.ZERO);

  private record Verdict(double captured, boolean accepted, String reason) {}

  private static MockTelemetryBackend backend;
  private static Vision vision;
  private static double resetAt;
  private static final List<Verdict> afterReset = new ArrayList<>();

  @BeforeAll
  static void moveTheRobot() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);

    var drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    var estimator =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            BEFORE,
            log.getTable("Drive"));
    vision =
        new Vision(
            VisionConstants.VISION.withSimSeed(8852),
            estimator,
            drive,
            log.getTable("Vision"),
            log.getTable("Sim"));

    drive.simulationStart();
    drive.placeInSim(BEFORE);
    run(drive, estimator, 0.5);

    resetAt = Timer.getMonotonicTimestamp();
    int resetIndex = backend.getActions().size();
    estimator.resetPose(AFTER);
    drive.placeInSim(AFTER);
    run(drive, estimator, 0.5);

    for (var camera : VisionConstants.VISION.cameras()) {
      afterReset.addAll(verdicts("/Vision/Cameras/" + camera.name() + "/", resetIndex));
    }
  }

  private static void run(Drive drive, PoseEstimator estimator, double seconds) {
    for (int i = 0; i < Math.round(seconds / LOOP); i++) {
      drive.updateYawRateHistory();
      estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      vision.periodic();
      drive.updateSim();
      vision.updateSim(drive.truePose().orElseThrow());
      SimHooks.stepTiming(LOOP);
    }
  }

  // Timestamp, Accepted and Reason are written in that order for each measurement.
  private static List<Verdict> verdicts(String table, int from) {
    var verdicts = new ArrayList<Verdict>();
    var actions = backend.getActions();
    double captured = Double.NaN;
    Boolean accepted = null;
    for (var action : actions.subList(from, actions.size())) {
      if (action.path().equals(table + "Timestamp") && action.value() instanceof Double time) {
        captured = time;
      } else if (action.path().equals(table + "Accepted") && action.value() instanceof Boolean a) {
        accepted = a;
      } else if (action.path().equals(table + "Reason")
          && action.value() instanceof MockTelemetryBackend.LogStringValue reason) {
        verdicts.add(new Verdict(captured, accepted, reason.value()));
      }
    }
    return verdicts;
  }

  @AfterAll
  static void close() {
    vision.close();
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @Test
  void aFrameCapturedBeforeTheResetIsRejected() {
    var stale = afterReset.stream().filter(v -> v.captured() < resetAt).toList();
    assertFalse(stale.isEmpty(), "no frame was in flight across the reset");
    for (var verdict : stale) {
      assertFalse(verdict.accepted(), "accepted " + verdict);
      assertEquals("CapturedBeforeReset", verdict.reason());
    }
  }

  @Test
  void aFrameCapturedAfterTheResetIsStillAccepted() {
    assertTrue(
        afterReset.stream().anyMatch(v -> v.captured() >= resetAt && v.accepted()),
        "nothing after the reset was accepted: " + afterReset);
  }
}
