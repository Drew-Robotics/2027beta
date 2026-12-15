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
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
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
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogStringValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// A single-tag frame that arrives after a reset and before the next odometry update, when the
// estimator has no heading to turn its range and bearing into the field with.
@ResourceLock("timing")
class NoHeadingHistoryTest {
  private static final double LOOP = 0.005;
  private static final double SETTLE = 0.2;
  private static final double LATENCY = 0.03;
  private static final int TAG = 6;
  private static final Camera CAMERA =
      new Camera(
          "crafted", new Transform3d(0.3, 0, 0.25, new Rotation3d(0, Math.toRadians(-15), 0)));
  private static final String TABLE = "/Vision/Cameras/" + CAMERA.name() + "/";

  private static MockTelemetryBackend backend;
  private static Vision vision;
  private static PhotonCameraSim coprocessor;
  private static Pose3d tag;

  @BeforeAll
  static void submitTheFrame() {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    tag = Field.loadField(Fields.FRC_2026_REBUILT_WELDED).getTagPose(TAG).orElseThrow();
    var approach = Rotation2d.fromDegrees(-45);
    var parked =
        new Pose2d(
            tag.toPose2d().getTranslation().plus(new Translation2d(2.5, 0).rotateBy(approach)),
            approach.plus(Rotation2d.PI));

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
            parked,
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
    drive.placeInSim(parked);
    for (int i = 0; i < Math.round(SETTLE / LOOP); i++) {
      drive.updateYawRateHistory();
      estimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
      drive.updateSim();
      SimHooks.stepTiming(LOOP);
    }

    estimator.resetPose(parked);
    coprocessor.submitProcessedFrame(frame(new Pose3d(parked).plus(CAMERA.robotToCamera())));
    vision.periodic();
  }

  private static PhotonPipelineResult frame(Pose3d camera) {
    long now = RobotController.getMonotonicTime();
    long capture = now - Math.round(LATENCY * 1e9);
    var seen = tag.relativeTo(camera);
    var t = seen.getTranslation();
    double yaw = -Math.toDegrees(Math.atan2(t.getY(), t.getX()));
    double pitch = Math.toDegrees(Math.atan2(t.getZ(), Math.hypot(t.getX(), t.getY())));
    var cameraToTag = new Transform3d(t, seen.getRotation());
    var corners =
        List.of(
            new TargetCorner(600, 380),
            new TargetCorner(680, 380),
            new TargetCorner(680, 420),
            new TargetCorner(600, 420));
    var target =
        new PhotonTrackedTarget(
            yaw, pitch, 1, 0, TAG, -1, -1, cameraToTag, cameraToTag, 0.1, corners, corners);
    return new PhotonPipelineResult(1, capture, now, 0, List.of(target), Optional.empty());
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
  void theFrameIsRejectedForWantOfAHeading() {
    assertEquals(false, backend.getLastValue(TABLE + "Accepted", Boolean.class));
    assertEquals(
        "NoHeadingHistory", backend.getLastValue(TABLE + "Reason", LogStringValue.class).value());
  }

  // Every per-verdict column gets one sample, so a log reader can zip them.
  @Test
  void everyPerVerdictColumnHasASample() {
    for (var column :
        List.of("Accepted", "Reason", "StdDevs", "AverageTagDistance", "TagCount", "Strategy")) {
      long samples =
          backend.getActions().stream()
              .filter(a -> a.path().equals(TABLE + column))
              .filter(a -> !(a.value() instanceof MockTelemetryBackend.KeepDuplicateValue))
              .filter(a -> !(a.value() instanceof MockTelemetryBackend.SetPropertyValue))
              .count();
      assertEquals(1, samples, column);
    }
  }
}
