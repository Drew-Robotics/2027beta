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
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MockTelemetryBackend.LogProtobufValue;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The robot parked a metre from centre facing blue, where PhotonLib's own sim sees tags 15 and 16
// on the blue tower wall through the blue hub.
@ResourceLock("timing")
class HiddenTagTest {
  private static final double LOOP = 0.005;
  private static final Pose2d PARKED = new Pose2d(-1.0, -0.18, Rotation2d.PI);
  private static final Camera CAMERA =
      new Camera("hub", new Transform3d(0.3, 0, 0.5, new Rotation3d(0, -0.2, 0)));
  private static final String REAR_PANEL = "GE-26306: Hub Rear Panel, Bottom_1";

  private static MockTelemetryBackend backend;
  private static Vision vision;

  @BeforeAll
  static void park() {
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
            VisionConstants.VISION.multiTagStdDevs(),
            VisionConstants.VISION.maxYawRate(),
            8852);
    vision = new Vision(config, estimator, drive, log.getTable("Vision"), log.getTable("Sim"));

    drive.simulationStart();
    drive.placeInSim(PARKED);
    for (int i = 0; i < 100; i++) {
      vision.periodic();
      drive.updateSim();
      vision.updateSim(drive.truePose().orElseThrow());
      SimHooks.stepTiming(LOOP);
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
  void hiddenTagsProduceNoTarget() {
    var seen = new HashSet<Integer>();
    for (var value : values("/Vision/Cameras/hub/Result")) {
      var result = (PhotonPipelineResult) ((LogProtobufValue<?>) value).value();
      result.getTargets().stream().map(PhotonTrackedTarget::getFiducialId).forEach(seen::add);
    }
    assertTrue(seen.containsAll(Set.of(3, 4, 13, 14)), "saw only " + seen);
    assertFalse(seen.contains(15) || seen.contains(16), "saw through the hub: " + seen);
  }

  @Test
  void everyFrameLogsTheVisibleAndHiddenTagsAndWhatHidEach() {
    var table = "/Sim/Vision/hub/";
    var visible = values(table + "VisibleTags");
    var hidden = values(table + "HiddenTags");
    var hiddenBy = values(table + "HiddenBy");
    assertFalse(visible.isEmpty(), "no frame logged");
    assertEquals(visible.size(), hidden.size(), "a hidden list per frame");
    assertEquals(visible.size(), hiddenBy.size(), "a blocker list per frame");

    assertEquals(Set.of(3L, 4L, 13L, 14L), ids(visible.getLast()));
    assertEquals(Set.of(15L, 16L), ids(hidden.getLast()));
    assertEquals(List.of(REAR_PANEL, REAR_PANEL), List.of((String[]) hiddenBy.getLast()));
  }

  private static Set<Long> ids(Object value) {
    return Arrays.stream((long[]) value).boxed().collect(Collectors.toSet());
  }

  private static List<Object> values(String path) {
    return backend.getActions().stream()
        .filter(a -> a.path().equals(path))
        .map(MockTelemetryBackend.Action::value)
        .filter(v -> !(v instanceof MockTelemetryBackend.KeepDuplicateValue))
        .toList();
  }
}
