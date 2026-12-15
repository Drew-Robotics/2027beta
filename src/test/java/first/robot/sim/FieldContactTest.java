// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import first.robot.DriveConstants;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

// Hand-built shapes with known dimensions, so each case has one thing in it.
class FieldContactTest {
  private static final double GRAVITY = 9.80665;
  private final SwerveSimConfig config = DriveConstants.simConfig();
  private final double halfWheelbase = DriveConstants.WHEELBASE.in(Meters) / 2;
  private final double staticLoad = DriveConstants.ROBOT_MASS.in(Kilograms) * GRAVITY / 4;

  // A 2026-style bump across the robot's path: 0.165 m tall and 1.128 m deep, a 28 mm flat top.
  private static final double BUMP_X = 2;
  private static final double BUMP_HEIGHT = 0.165;
  private static final double BUMP_DEPTH = 1.128;

  @Test
  void aRobotCrossingTheBumpPitchesOverItAndComesDownTheFarSide() {
    var run = new PlantRun(config.withField(bump()), Pose2d.ZERO).run(8, 3);

    assertTrue(run.sim.truePose().getX() > BUMP_X + BUMP_DEPTH, "stuck at " + run.sim.truePose());
    assertTrue(run.maxPitchDegrees > 10, "pitched only " + run.maxPitchDegrees + " degrees");
    assertTrue(run.maxRollDegrees < 1, "rolled " + run.maxRollDegrees + " degrees going straight");
    assertTrue(run.maxHeight > BUMP_HEIGHT * 0.8, "never rose onto the bump: " + run.maxHeight);
    assertEquals(0, run.sim.truePose().getZ(), 0.005, "not back on the floor");
  }

  @Test
  void aRobotCrossingTheBumpAtAnAngleRollsAsWellAsPitches() {
    var run =
        new PlantRun(config.withField(bump()), new Pose2d(0, 0, Rotation2d.fromDegrees(30)))
            .pointWheels(Rotation2d.fromDegrees(-30))
            .run(8, 3);

    assertTrue(run.maxPitchDegrees > 10, "pitched only " + run.maxPitchDegrees + " degrees");
    assertTrue(run.maxRollDegrees > 3, "rolled only " + run.maxRollDegrees + " degrees");
  }

  // With the bumper at the bottom of the 2026 zone, its front edge is lower than the bump's ramp
  // by the time the wheels reach it.
  @Test
  void aLowBumperMeetsTheBumpBeforeTheWheelsDo() {
    double bumperOverhang = config.chassis().bumperLength().in(Meters) / 2 - halfWheelbase;
    double rampStart = BUMP_X - BUMP_DEPTH / 2;
    var run = new PlantRun(config.withField(bump()), Pose2d.ZERO);
    while (run.sim.truePose().getX() + halfWheelbase < rampStart) {
      run.watchChassis(4, 0.01);
    }

    assertTrue(
        run.chassisTouched,
        "the bumper, "
            + Math.round(bumperOverhang * 1000)
            + " mm past the front axle, never touched the ramp");
  }

  @Test
  void aBarLowerThanTheRobotStopsItAndAShorterRobotPassesUnder() {
    double barFace = BUMP_X - 0.15;
    var tall = new PlantRun(config.withField(bar()), Pose2d.ZERO).run(6, 3);
    var short_ =
        new PlantRun(
                config.withField(bar()).withChassis(config.chassis().withHeight(Meters.of(0.5))),
                Pose2d.ZERO)
            .run(6, 3);

    double frameHalf = config.chassis().frameLength().in(Meters) / 2;
    assertEquals(
        barFace - frameHalf, tall.sim.truePose().getX(), 0.05, "the tall robot was not stopped");
    assertTrue(short_.sim.truePose().getX() > BUMP_X + 1, "the short robot did not pass under");
    assertTrue(short_.maxPitchDegrees < 1, "the short robot touched the bar");
  }

  // A tread meets a ramp at its front edge, before its axle is over the ramp's start, and the load
  // it takes is the damper meeting the ramp's climb rate, not a jump in the spring.
  @Test
  void aWheelFeelsARampBeforeItsAxleIsOverIt() {
    double start = 1;
    double angle = Math.toRadians(10);
    double height = 0.05;
    double ramp = height / Math.tan(angle);
    var field =
        CollisionModel.floor()
            .with(
                hull(
                    new double[][] {
                      {start, -1, 0}, {start, 1, 0},
                      {start + ramp, -1, height}, {start + ramp, 1, height},
                      {start + ramp + 2, -1, height}, {start + ramp + 2, 1, height},
                      {start + ramp + 2, -1, 0}, {start + ramp + 2, 1, 0}
                    }));
    var run = new PlantRun(config.withField(field), Pose2d.ZERO);
    double risenAt = Double.NaN;
    double peak = 0;
    double speedAtRamp = 0;
    while (run.sim.truePose().getX() + halfWheelbase < start + ramp) {
      run.run(3, PlantRun.SUB_STEP);
      double axle = run.sim.truePose().getX() + halfWheelbase;
      double load = run.sim.wheelLoads()[0];
      if (Double.isNaN(risenAt) && load > staticLoad * 1.1) {
        risenAt = axle;
        speedAtRamp = run.sim.trueVelocity().vx;
      }
      peak = Math.max(peak, load);
    }

    assertTrue(risenAt < start, "the load rose only with the axle at " + risenAt);
    double damped = staticLoad + SwerveDriveSim.WHEEL_DAMPING * speedAtRamp * Math.sin(angle);
    assertTrue(peak < damped * 1.5, "a " + Math.round(peak) + " N spike at the ramp's foot");
  }

  // Each tyre pushes in the plane of the ground under it, so on a side slope the wheels hold the
  // robot across it and carry its weight's share normal to it.
  @Test
  void aRobotParkedAcrossASlopeHoldsAndCarriesItsWeightNormalToIt() {
    double angle = Math.toRadians(10);
    var slope =
        new CollisionModel(List.of())
            .with(
                new CollisionModel.Box(
                    new Pose3d(
                        new Translation3d(0, 0.5 * Math.sin(angle), -0.5 * Math.cos(angle)),
                        new Rotation3d(angle, 0, 0)),
                    20,
                    20,
                    1));
    var run = new PlantRun(config.withField(slope), Pose2d.ZERO).run(0, 1);
    var settled = run.sim.truePose();
    run.run(0, 2);

    double carried = Arrays.stream(run.sim.wheelLoads()).sum();
    double weight = DriveConstants.ROBOT_MASS.in(Kilograms) * GRAVITY;
    assertEquals(weight * Math.cos(angle), carried, weight * 0.02, "the slope's normal load");
    assertEquals(settled.getY(), run.sim.truePose().getY(), 0.005, "the robot slid down the slope");
    assertEquals(
        Math.toDegrees(angle),
        Math.abs(Math.toDegrees(run.sim.trueAttitude().getX())),
        0.5,
        "the robot is not lying on the slope");
    assertFalse(run.state()[0].slipping(), "a wheel is slipping on a 10 degree slope");
  }

  private static CollisionModel bump() {
    double front = BUMP_X - BUMP_DEPTH / 2;
    double back = BUMP_X + BUMP_DEPTH / 2;
    double halfTop = 0.014;
    double halfWidth = 0.927;
    return CollisionModel.floor()
        .with(
            hull(
                new double[][] {
                  {front, -halfWidth, 0},
                  {front, halfWidth, 0},
                  {back, -halfWidth, 0},
                  {back, halfWidth, 0},
                  {BUMP_X - halfTop, -halfWidth, BUMP_HEIGHT},
                  {BUMP_X - halfTop, halfWidth, BUMP_HEIGHT},
                  {BUMP_X + halfTop, -halfWidth, BUMP_HEIGHT},
                  {BUMP_X + halfTop, halfWidth, BUMP_HEIGHT}
                }));
  }

  // Its underside 0.565 m off the floor, like the 2026 trench.
  private static CollisionModel bar() {
    return CollisionModel.floor()
        .with(new CollisionModel.Box(new Pose3d(BUMP_X, 0, 0.615, Rotation3d.ZERO), 0.3, 1.6, 0.1));
  }

  private static CollisionModel.ConvexHull hull(double[][] points) {
    return new CollisionModel.ConvexHull(
        Arrays.stream(points).map(p -> new Translation3d(p[0], p[1], p[2])).toList());
  }
}
