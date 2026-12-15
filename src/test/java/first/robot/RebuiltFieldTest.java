// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import first.robot.sim.CollisionModel;
import first.robot.sim.SwerveDriveSim;
import first.robot.sim.SwerveSimConfig;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

// The 2026 collision model as the tool wrote it, driven over. Positions are from the field model:
// the blue-side bump spans x 3.30 to 4.00 at y 1.7, the trench and the hub x 3.05 to 4.24, the
// trench at y -3.3 with its arm across it at x 3.645, 0.565 m up, and the hub's face across y = 0.
class RebuiltFieldTest {
  private static final int MODULES = 4;
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final double TRENCH_ARM_X = 3.645;
  private static CollisionModel field;

  private final SwerveSimConfig config = DriveConstants.simConfig();

  @BeforeAll
  static void readField() {
    field =
        CollisionModelFile.read(Path.of("src/main/deploy").resolve(FieldConstants.COLLISION_MODEL));
  }

  @Test
  void theFileHasAFloorAndEveryShapeLoads() {
    assertTrue(field.shapes().size() > 1000, field.shapes().size() + " shapes");
    var sim = new SwerveDriveSim(config.withField(field));
    sim.resetPose(Pose2d.ZERO);

    drive(sim, 0, 1);

    assertEquals(0, sim.truePose3d().getZ(), 0.005, "the robot is not resting on the floor");
    assertFalse(sim.chassisTouchesField(), "the robot starts inside a field part");
  }

  @Test
  void theRealBumpPitchesTheRobotAndItCrosses() {
    var sim = new SwerveDriveSim(config.withField(field));
    sim.resetPose(new Pose2d(2.0, 1.7, Rotation2d.ZERO));

    double maxPitch = 0;
    for (int step = 0; step < 2000; step++) {
      drive(sim, 8, SUB_STEP);
      maxPitch = Math.max(maxPitch, Math.abs(Math.toDegrees(sim.trueAttitude().getY())));
    }

    assertTrue(maxPitch > 10, "pitched only " + maxPitch + " degrees");
    assertTrue(sim.truePose().getX() > 4.0, "stuck at " + sim.truePose());
  }

  @Test
  void theTrenchStopsATallRobotAndPassesAShortOne() {
    var tall = new SwerveDriveSim(config.withField(field));
    tall.resetPose(new Pose2d(1.5, -3.3, Rotation2d.ZERO));
    var short_ =
        new SwerveDriveSim(
            config.withField(field).withChassis(config.chassis().withHeight(Meters.of(0.5))));
    short_.resetPose(new Pose2d(1.5, -3.3, Rotation2d.ZERO));

    drive(tall, 6, 3);
    drive(short_, 6, 3);

    double frameHalf = config.chassis().frameLength().in(Meters) / 2;
    assertTrue(
        tall.truePose().getX() + frameHalf < TRENCH_ARM_X,
        "the trench arm let a 30 in robot through: " + tall.truePose());
    assertTrue(short_.truePose().getX() > 4.24, "a 0.5 m robot did not pass under the trench");
  }

  @Test
  void theHubStopsTheRobotAtItsFace() {
    var sim = new SwerveDriveSim(config.withField(field));
    sim.resetPose(new Pose2d(1.5, 0, Rotation2d.ZERO));

    drive(sim, 6, 2);

    double bumperHalf = config.chassis().bumperLength().in(Meters) / 2;
    assertTrue(sim.truePose().getX() + bumperHalf < 3.1, "drove into the hub: " + sim.truePose());
    assertTrue(sim.chassisTouchesField(), "stopped short of the hub");
  }

  private static void drive(SwerveDriveSim sim, double volts, double seconds) {
    var driveVolts = new double[MODULES];
    Arrays.fill(driveVolts, volts);
    var steerVolts = new double[MODULES];
    int steps = (int) Math.round(seconds / SUB_STEP);
    for (int step = 0; step < steps; step++) {
      sim.update(driveVolts, steerVolts, SUB_STEP);
    }
  }
}
