// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The logged true pose, read back from the sim table while the real drive mechanism crosses the
// 2026 blue-side bump (x 3.30 to 4.00 at y 1.7). Loose on purpose: the plant's numbers are
// RebuiltFieldTest's; this checks the log carries the third dimension.
class TruePoseLogTest {
  private static final String TRUE_POSE = "/Sim/TruePose";
  private static final int LOOPS = 800;

  private static Drive drive;
  private static MockTelemetryBackend backend;

  @BeforeAll
  static void buildDrive() {
    HAL.initialize();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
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
  }

  @AfterAll
  static void closeBackend() {
    TelemetryRegistry.reset();
    backend.close();
  }

  @Test
  void theLoggedTruePoseRisesAndPitchesOverTheBump() {
    drive.placeInSim(new Pose2d(2.0, 1.7, Rotation2d.ZERO));

    double maxHeight = 0;
    double maxPitchDegrees = 0;
    double maxX = 0;
    for (int loop = 0; loop < LOOPS; loop++) {
      drive.setVelocities(new ChassisVelocities(2, 0, 0));
      drive.updateSim();
      var pose = loggedTruePose();
      maxHeight = Math.max(maxHeight, pose.getZ());
      maxPitchDegrees =
          Math.max(maxPitchDegrees, Math.abs(Math.toDegrees(pose.getRotation().getY())));
      maxX = Math.max(maxX, pose.getX());
    }

    assertTrue(maxX > 4.0, "never crossed the bump, reached x " + maxX);
    assertTrue(maxHeight > 0.1, "the logged true pose never rose: " + maxHeight + " m");
    assertTrue(maxPitchDegrees > 5, "the logged true pose pitched only " + maxPitchDegrees);
  }

  // The clock moves on only after updateSim, so the pose it steps to belongs to the next loop.
  @Test
  void theLoggedTruePoseIsTheOneTheLoopStartedWith() {
    drive.placeInSim(new Pose2d(0, 0, Rotation2d.ZERO));
    for (int loop = 0; loop < 100; loop++) {
      drive.setVelocities(new ChassisVelocities(2, 0, 0));
      var atLoopStart = drive.truePose().orElseThrow();
      drive.updateSim();
      assertEquals(atLoopStart, loggedTruePose(), "loop " + loop);
    }
    assertTrue(loggedTruePose().getX() > 0.1, "never got moving");
  }

  private static Pose3d loggedTruePose() {
    var logged = backend.getLastValue(TRUE_POSE, MockTelemetryBackend.LogStructValue.class);
    assertNotNull(logged, "nothing logged at " + TRUE_POSE);
    return assertInstanceOf(Pose3d.class, logged.value(), "the logged true pose is not 3D");
  }
}
