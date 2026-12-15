// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogStringValue;
import org.wpilib.telemetry.MockTelemetryBackend.LogStructValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// One crafted multi-tag frame, solved to a robot two metres past the red alliance wall, handed to
// the camera's NetworkTables topics as a coprocessor would and read by Vision.periodic().
@ResourceLock("timing")
class OffFieldMeasurementTest {
  private static final double LOOP = 0.005;
  private static final double SETTLE = 0.2;
  private static final double LATENCY = 0.03;
  private static final Pose2d PARKED = new Pose2d(-6.0, 0, Rotation2d.PI);
  private static final Camera CAMERA =
      new Camera("crafted", new Transform3d(0.3, 0, 0.5, new Rotation3d(0, -0.2, 0)));
  private static final Pose3d OFF_FIELD = new Pose3d(-10.3, 0, 0, new Rotation3d(0, 0, Math.PI));

  private static MockTelemetryBackend backend;
  private static Vision vision;
  private static PhotonCameraSim coprocessor;
  private static Pose3d before;
  private static Pose3d after;

  @BeforeAll
  static void submitTheFrame() {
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
            PARKED,
            log.getTable("Drive"));
    var config =
        new VisionConfig(
            List.of(CAMERA),
            VisionConstants.VISION.stdDevModel(),
            VisionConstants.VISION.maxYawRate(),
            8852);
    vision = new Vision(config, estimator, drive, log.getTable("Vision"), log.getTable("Sim"));
    coprocessor = new PhotonCameraSim(new PhotonCamera(CAMERA.name()));

    drive.simulationStart();
    drive.placeInSim(PARKED);
    estimator.resetPose(PARKED);
    // Long enough that the yaw-rate history covers the frame's capture and the reset precedes it.
    for (int i = 0; i < Math.round(SETTLE / LOOP); i++) {
      drive.updateYawRateHistory();
      estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      drive.updateSim();
      SimHooks.stepTiming(LOOP);
    }

    drive.updateYawRateHistory();
    estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    before = estimator.getEstimatedPose3d();
    coprocessor.submitProcessedFrame(frame(OFF_FIELD.plus(CAMERA.robotToCamera())));
    vision.periodic();
    after = estimator.getEstimatedPose3d();
  }

  // Which tags the solve names does not matter to a pose off the field.
  private static PhotonPipelineResult frame(Pose3d camera) {
    long now = RobotController.getMonotonicTime();
    long capture = now - Math.round(LATENCY * 1e9);
    var corners =
        List.of(
            new TargetCorner(600, 380),
            new TargetCorner(680, 380),
            new TargetCorner(680, 420),
            new TargetCorner(600, 420));
    var targets =
        List.of(
            new PhotonTrackedTarget(
                0, 0, 1, 0, 9, -1, -1, new Transform3d(), new Transform3d(), 0, corners, corners));
    var fieldToCamera = new Transform3d(camera.getTranslation(), camera.getRotation());
    var solve =
        new MultiTargetPNPResult(new PnpResult(fieldToCamera, 0.1), List.of((short) 9, (short) 10));
    return new PhotonPipelineResult(1, capture, now, 0, targets, Optional.of(solve));
  }

  @AfterAll
  static void close() {
    coprocessor.close();
    vision.close();
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @Test
  void anOffFieldMeasurementIsRejectedAsOutsideTheField() {
    var table = "/Vision/Cameras/" + CAMERA.name() + "/";
    var measurement = backend.getLastValue(table + "Measurement", LogStructValue.class);
    assertEquals(OFF_FIELD, measurement.value());
    assertEquals(
        "OutsideField", backend.getLastValue(table + "Reason", LogStringValue.class).value());
    assertEquals(false, backend.getLastValue(table + "Accepted", Boolean.class));
  }

  @Test
  void theEstimateIsUnchanged() {
    assertEquals(before, after);
  }
}
