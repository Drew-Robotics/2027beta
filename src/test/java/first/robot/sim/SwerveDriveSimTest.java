// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.Constants;
import first.robot.DriveConstants;
import first.robot.FieldConstants;
import java.util.Arrays;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;

class SwerveDriveSimTest {
  private static final int MODULES = 4;
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS =
      (int) Math.round(Constants.LOOP_PERIOD.in(Seconds) / SUB_STEP);

  private static final double DRIVE_VOLTS = 6.0;
  private static final Time SETTLE = Seconds.of(2);
  private static final Time SPIN = Seconds.of(2);

  private final SwerveSimConfig config = DriveConstants.simConfig();
  private SwerveDriveSim sim = new SwerveDriveSim(config);
  private final double[] driveVolts = new double[MODULES];
  private final double[] steerVolts = new double[MODULES];
  private final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];

  private SimModuleState[] state;

  @BeforeEach
  void buildSteerLoops() {
    var gains = DriveConstants.onboardGains(DriveConstants.SIM_GAINS).steer();
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i] = OnboardLoopSim.position(gains.kP(), gains.kD(), gains.dFilter());
    }
    state = sim.moduleStates();
  }

  @Test
  void aConstantVoltageSettlesAtTheFreeSpeedThatVoltageBuys() {
    Arrays.fill(driveVolts, DRIVE_VOLTS);

    advance(Seconds.of(3));

    // Terminal is where the motor draws only the current that holds off the rolling resistance,
    // so the applied volts less that current's drop are all back-EMF: the rotor turns at those
    // volts times Kv and the wheel at that over the reduction.
    var motor = DCMotor.getNeoVortex(1);
    double rollingAmps =
        config.drive().friction().in(NewtonMeters) / (motor.Kt * DriveConstants.DRIVE_REDUCTION);
    double expected =
        (DRIVE_VOLTS - rollingAmps * motor.R) * motor.Kv / DriveConstants.DRIVE_REDUCTION;
    assertEquals(
        expected,
        state[0].wheelVelocityRadPerSec(),
        expected * 0.01,
        "the wheel did not reach the free speed " + DRIVE_VOLTS + " volts buys");
    assertEquals(
        expected * config.wheelRadius().in(Meters),
        sim.trueVelocity().vx,
        expected * config.wheelRadius().in(Meters) * 0.01,
        "the chassis is not moving at the speed its wheels are turning");
  }

  @Test
  void pureRotationTurnsTheRobotAndDoesNotMoveIt() {
    var kinematics = new SwerveDriveKinematics(config.moduleLocations());
    var targets = kinematics.toSwerveModuleVelocities(new ChassisVelocities(0, 0, 1));
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i].setSetpoint(
          DriveConstants.steerSetpoint(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), targets[i].angle));
    }

    advance(SETTLE);
    Arrays.fill(driveVolts, DRIVE_VOLTS);
    advance(SPIN);

    assertTrue(
        Math.abs(sim.trueVelocity().omega) > 5, "the robot is not turning: " + sim.trueVelocity());
    assertEquals(
        0,
        sim.truePose().toPose2d().getTranslation().getNorm(),
        0.01,
        "the robot translated while spinning: " + sim.truePose());
  }

  // The controller reports what it applied, and under a current limit that is not what it was
  // asked for: the two only meet once the wheel is turning fast enough that the back-EMF carries
  // most of the command.
  @Test
  void theAppliedVoltsAreTheLimitedOnesUntilTheWheelIsUpToSpeed() {
    double limited = config.drive().currentLimit().in(Amps) * config.drive().motor().R;
    Arrays.fill(driveVolts, 12.0);

    state = sim.update(driveVolts, steerVolts, SUB_STEP);

    assertEquals(
        limited,
        state[0].driveAppliedVolts(),
        limited * 0.02,
        "a step from rest was applied as more than the current limit allows");

    advance(Seconds.of(3));

    assertTrue(
        state[0].driveAppliedVolts() > 11.0,
        "the wheel is at speed and the command is still being limited: "
            + state[0].driveAppliedVolts());
  }

  @Test
  void theBatterySagsUnderTheCurrentItIsAskedFor() {
    Arrays.fill(driveVolts, 12.0);

    advance(Constants.LOOP_PERIOD);

    assertTrue(
        sim.batteryVoltage().lt(Volts.of(11)),
        "accelerating four modules from a stop did not sag the battery: " + sim.batteryVoltage());

    advance(Seconds.of(3));

    assertEquals(
        12.0,
        sim.batteryVoltage().in(Volts),
        0.5,
        "the battery did not recover once the wheels stopped accelerating");
  }

  // The whole of the floaty-simulation bug: the SPARK's feedback output is a duty cycle, so a
  // model that reads kP as volts steers at a twelfth of the authority the device has. A 90-degree
  // step took 895 ms on the log that found this; the module physically slews a turn in 274 ms.
  @Test
  void aQuarterTurnStepSettlesInsideTheTimeADriverWouldNotice() {
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i].setSetpoint(DriveConstants.steerMotorRotations(0.25));
    }

    double settled = settleTime(0.25, Degrees.of(5), Seconds.of(1));

    assertTrue(
        settled < 0.3, "steer took " + Math.round(settled * 1000) + " ms to settle a quarter turn");
  }

  // Both SPARKs idle in brake, and zero volts into the plant is the short across the motor that
  // makes. A coasting module would hold its speed here instead. The short decays with a timescale
  // near 0.27 s on R3, so the window is several of them long.
  @Test
  void aWheelHandedZeroVoltsBrakesRatherThanCoasting() {
    Arrays.fill(driveVolts, DRIVE_VOLTS);
    advance(Seconds.of(3));
    double rolling = state[0].wheelVelocityRadPerSec();
    assertTrue(rolling > 1, "the wheel never spun up");

    Arrays.fill(driveVolts, 0);
    advance(Seconds.of(1.5));

    assertTrue(
        state[0].wheelVelocityRadPerSec() < rolling * 0.02,
        "a wheel handed zero volts kept rolling at "
            + state[0].wheelVelocityRadPerSec()
            + " of "
            + rolling);
  }

  // The other half of the floaty-simulation bug. The battery model was charged the winding
  // current, so four drives held at their limit down at a couple of volts read as 240 A and sagged
  // the rail to its floor -- at exactly the moment a launch needs the volts. A log measured 1440 ms
  // from rest to 90% of a request over 4 m/s.
  @Test
  void aFullThrottleLaunchReachesSpeedInTheTimeTheCurrentLimitAllows() {
    Arrays.fill(driveVolts, 12.0);

    double launched = timeToSpeed(4.0, Seconds.of(3));

    assertTrue(
        launched < 1.0, "the launch took " + Math.round(launched * 1000) + " ms to reach 4 m/s");
  }

  // A launch is current-limited, and a motor at its limit down at a couple of volts is a small
  // load on the pack. A rail that collapses here is charging the battery the winding's amps, which
  // is four times the limit into the pack's 20 milliohms: about 7 V from the first step on.
  //
  // Read early, while the motors really are down at a couple of volts. Later in a launch the duty
  // climbs toward full at the limit, the pack does carry the limit, and a correct model sags as far
  // as the broken one did.
  @Test
  void aLaunchDoesNotCollapseTheRail() {
    Arrays.fill(driveVolts, 12.0);

    advance(Seconds.of(0.1));

    assertTrue(
        sim.batteryVoltage().gt(Volts.of(9)),
        "four current-limited modules sagged the pack to " + sim.batteryVoltage());
  }

  @Test
  void aRobotLeftAloneStaysExactlyWhereItIs() {
    advance(Seconds.of(1));

    assertPoseNear(Pose2d.ZERO, sim.truePose().toPose2d());
    assertEquals(0, sim.truePose().getZ(), 1e-4, "the robot is not resting on the floor");
    assertFalse(sim.chassisTouchesField(), "the belly pan or a bumper is on the floor");
  }

  // Grip is 2.95 times what the current limit can ask for, and the load on each wheel is static.
  @Test
  void aStraightLaunchNeverSlips() {
    Arrays.fill(driveVolts, 12.0);

    int ticks = (int) Math.round(1.0 / Constants.LOOP_PERIOD.in(Seconds));
    for (int tick = 0; tick < ticks; tick++) {
      tick();
      for (int i = 0; i < MODULES; i++) {
        assertFalse(state[i].slipping(), "module " + i + " slipped on a straight launch");
      }
    }
  }

  // The friction model's job: nothing else stops a chassis sliding across its wheels. Turning
  // them a quarter turn at speed asks for more than the tyres hold, so they slide, and the robot
  // still ends up going where they point.
  @Test
  void aQuarterTurnAtSpeedSlidesAndThenGoesWhereTheWheelsPoint() {
    Arrays.fill(driveVolts, 12.0);
    advance(Seconds.of(2));
    assertTrue(sim.trueVelocity().vx > 5, "the robot never reached speed: " + sim.trueVelocity());

    for (int i = 0; i < MODULES; i++) {
      steerLoops[i].setSetpoint(DriveConstants.steerMotorRotations(0.25));
    }
    boolean slipped = false;
    int ticks = (int) Math.round(1.5 / Constants.LOOP_PERIOD.in(Seconds));
    for (int tick = 0; tick < ticks; tick++) {
      tick();
      slipped |= state[0].slipping();
    }

    assertTrue(slipped, "a quarter turn at speed never broke the tyres loose");
    assertFalse(state[0].slipping(), "the tyres never gripped again");
    assertEquals(0, sim.trueVelocity().vx, 0.2, "the robot is still sliding across its wheels");
    assertTrue(
        sim.trueVelocity().vy > 3,
        "the robot is not going where its wheels point: " + sim.trueVelocity());
  }

  // Across the wheels, which only the tyres' grip holds.
  @Test
  void aPushTheTyresCanHoldDoesNotMoveARobotAtRest() {
    sim.applyExternalForce(0, 0.5 * grip(), 1);

    advance(Seconds.of(1));

    assertEquals(0, sim.truePose().getY(), 0.005, "the tyres gave way under half their grip");
  }

  // Along the wheels, which roll against nothing but a shorted motor. Pushed for half a second,
  // the robot rolls, and once the push is over the motors brake it to a stop.
  @Test
  void aPushAlongTheWheelsRollsTheRobotOnlyForAsLongAsItLasts() {
    sim.applyExternalForce(0.3 * grip(), 0, 0.5);

    advance(Seconds.of(0.5));
    double pushedTo = sim.truePose().getX();
    assertTrue(pushedTo > 0.1, "the push rolled the robot only " + pushedTo + " m");

    advance(Seconds.of(1.5));
    assertEquals(0, sim.trueVelocity().vx, 0.01, "the robot is still being pushed");
    assertEquals(0, sim.truePose().getY(), 0.005, "a push along x moved the robot sideways");
  }

  private double grip() {
    return config.wheelFriction() * config.mass().in(Kilograms) * 9.81;
  }

  // Driven into the wall, the body stops and the wheels stop with it: grip is well above what the
  // motors push with, so nothing spins. Each motor sits at its current limit.
  @Test
  void aRobotPinnedOnTheWallStallsAtTheCurrentLimitWithoutSpinningItsWheels() {
    double fieldLength = FieldConstants.FIELD_LENGTH.in(Meters);
    sim =
        new SwerveDriveSim(
            config.withField(
                CollisionModel.walledFloor(fieldLength, FieldConstants.FIELD_WIDTH.in(Meters))));
    state = sim.moduleStates();
    double contact = (fieldLength - config.chassis().bumperLength().in(Meters)) / 2;
    sim.resetPose(new Pose2d(contact - 1, 0, Rotation2d.ZERO));
    Arrays.fill(driveVolts, 12.0);

    advance(Seconds.of(3));

    assertEquals(contact, sim.truePose().getX(), 0.01, "the robot is not resting on the wall");
    assertEquals(0, sim.trueVelocity().vx, 0.01, "the robot is still moving");
    assertEquals(0, state[0].wheelVelocityRadPerSec(), 0.1, "a pinned wheel is spinning");
    assertFalse(state[0].slipping(), "a pinned wheel is slipping");
    assertTrue(sim.chassisTouchesField(), "the bumper is not on the wall");
    double stall = config.drive().currentLimit().in(Amps) * config.drive().motor().R;
    assertEquals(stall, state[0].driveAppliedVolts(), stall * 0.05, "not at the current limit");
    assertEquals(10.4, sim.batteryVoltage().in(Volts), 0.3, "the stalled pack");
  }

  // A full stop, then a placement. The wheels keep the turns they have made, so no encoder jumps.
  @Test
  void resettingThePoseStopsTheRobotAndKeepsItsEncoders() {
    Arrays.fill(driveVolts, DRIVE_VOLTS);
    advance(Seconds.of(1));
    double travelled = state[0].wheelPositionRad();
    var placed = new Pose2d(2, -1, Rotation2d.CCW_PI_2);

    sim.resetPose(placed);
    state = sim.moduleStates();

    assertPoseNear(placed, sim.truePose().toPose2d());
    assertEquals(0, sim.trueVelocity().vx, 1e-12);
    assertEquals(0, state[0].wheelVelocityRadPerSec(), 1e-12);
    assertEquals(travelled, state[0].wheelPositionRad(), 1e-12);
  }

  // Seconds until the chassis is at least this fast, or the timeout if it never is.
  private double timeToSpeed(double metresPerSecond, Time timeout) {
    int ticks = (int) Math.round(timeout.in(Seconds) / Constants.LOOP_PERIOD.in(Seconds));
    for (int tick = 0; tick < ticks; tick++) {
      tick();
      if (Math.hypot(sim.trueVelocity().vx, sim.trueVelocity().vy) >= metresPerSecond) {
        return (tick + 1) * Constants.LOOP_PERIOD.in(Seconds);
      }
    }
    return timeout.in(Seconds);
  }

  // A launch is where this broke: the plant clamps against the rail from before the step and the
  // pack sags during it, so dividing the applied volts by the later number reported a duty cycle
  // of 1.65. Applied output is what ADR 0009's characterisation column is built from.
  @Test
  void theAppliedOutputStaysADutyCycleThroughAnAccelerationThatSagsThePack() {
    Arrays.fill(driveVolts, 12.0);
    // Half a turn of error, which asks the steer loop for more volts than the rail has.
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i].setSetpoint(DriveConstants.steerMotorRotations(0.5));
    }

    int ticks = (int) Math.round(1.0 / Constants.LOOP_PERIOD.in(Seconds));
    for (int tick = 0; tick < ticks; tick++) {
      tick();
      double rail = sim.appliedRailVoltage().in(Volts);
      for (int i = 0; i < MODULES; i++) {
        assertTrue(
            Math.abs(state[i].driveAppliedVolts()) <= rail + 1e-9,
            "drive applied " + state[i].driveAppliedVolts() + " volts against a " + rail + " rail");
        assertTrue(
            Math.abs(state[i].steerAppliedVolts()) <= rail + 1e-9,
            "steer applied " + state[i].steerAppliedVolts() + " volts against a " + rail + " rail");
      }
    }
  }

  // The current limit cuts the duty cycle back toward zero and no further, so it does not hold a
  // braking current down: a reversal at speed is shorted windings, and what bounds it is the tyre.
  // The pack is charged nothing for a motor pushing power back into it.
  // On a centre of mass at the floor, so no wheel unloads;
  // hardBrakingMovesTheLoadOntoTheFrontWheels covers the other case.
  @Test
  void aHardReversalBrakesPastTheCurrentLimitAndInsideTheTyresGripWithoutSaggingThePack() {
    sim =
        new SwerveDriveSim(
            config.withChassis(config.chassis().withCentreOfMassHeight(Meters.of(0.001))));
    state = sim.moduleStates();
    Arrays.fill(driveVolts, 12.0);
    advance(Seconds.of(3));
    double rolling = sim.trueVelocity().vx;
    assertTrue(rolling > 4, "the wheels never reached speed: " + rolling);

    Arrays.fill(driveVolts, -12.0);
    double started = sim.trueVelocity().vx;
    double railFloor = 12.0;
    boolean slipped = false;
    int ticks = (int) Math.round(0.25 / Constants.LOOP_PERIOD.in(Seconds));
    for (int i = 0; i < ticks; i++) {
      tick();
      railFloor = Math.min(railFloor, sim.batteryVoltage().in(Volts));
      slipped |= state[0].slipping();
    }
    double decel = (started - sim.trueVelocity().vx) / 0.25;

    // Four modules, each turning the limit into torque at the wheel and that into a share of the
    // robot's mass. Nothing here is a gain.
    double limit =
        4
            * config.drive().currentLimit().in(Amps)
            * config.drive().motor().Kt
            * DriveConstants.DRIVE_REDUCTION
            / (DriveConstants.ROBOT_MASS.in(Kilograms) * DriveConstants.WHEEL_RADIUS.in(Meters));
    double grip = config.wheelFriction() * 9.80665;

    assertTrue(decel > limit * 1.5, "braking was held to the current limit: " + decel);
    assertTrue(decel <= grip, "braking at " + decel + " is more than the tyres can hold");
    assertTrue(slipped, "shorted windings at top speed did not break the tyres loose");
    assertTrue(railFloor > 10, "a regenerating pack sagged to " + railFloor + " volts");
  }

  // Braking pushes the load forward onto the front wheels. The back ones, unloaded, lose grip
  // first, and shorted windings at speed then spin them backwards against the ground.
  @Test
  void hardBrakingMovesTheLoadOntoTheFrontWheels() {
    Arrays.fill(driveVolts, 12.0);
    advance(Seconds.of(3));

    Arrays.fill(driveVolts, -12.0);
    advance(Seconds.of(0.05));

    double[] loads = sim.wheelLoads();
    double front = loads[0] + loads[1];
    double back = loads[2] + loads[3];
    assertTrue(front > 2 * back, "braking left the load at front " + front + ", back " + back);
    assertTrue(state[2].slipping(), "an unloaded back wheel kept its grip under hard braking");
    assertTrue(sim.trueAttitude().getY() > 0, "the nose did not dip: " + sim.trueAttitude());
  }

  // The plant's engine keeps its poses in single precision.
  private static void assertPoseNear(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), 1e-5, "x");
    assertEquals(expected.getY(), actual.getY(), 1e-5, "y");
    assertEquals(
        0, expected.getRotation().minus(actual.getRotation()).getRadians(), 1e-5, "heading");
  }

  // Seconds until every module is inside tolerance of the setpoint, or the timeout if it never is.
  private double settleTime(double setpointRotations, Angle tolerance, Time timeout) {
    int ticks = (int) Math.round(timeout.in(Seconds) / Constants.LOOP_PERIOD.in(Seconds));
    for (int tick = 0; tick < ticks; tick++) {
      tick();
      boolean all = true;
      for (int i = 0; i < MODULES; i++) {
        double error =
            MathUtil.inputModulus(setpointRotations - state[i].azimuth().getRotations(), -0.5, 0.5);
        all &= Math.abs(error) <= tolerance.in(Rotations);
      }
      if (all) {
        return (tick + 1) * Constants.LOOP_PERIOD.in(Seconds);
      }
    }
    return timeout.in(Seconds);
  }

  private void advance(Time duration) {
    int ticks = (int) Math.round(duration.in(Seconds) / Constants.LOOP_PERIOD.in(Seconds));
    for (int i = 0; i < ticks; i++) {
      tick();
    }
  }

  // One robot loop period, sub-stepped at the controller's own rate with the setpoints held
  // across the sub-steps: what a 200 Hz robot commanding a 1 kHz loop actually looks like.
  private void tick() {
    for (int step = 0; step < SUB_STEPS; step++) {
      double rail = sim.batteryVoltage().in(Volts);
      for (int i = 0; i < MODULES; i++) {
        steerVolts[i] =
            steerLoops[i].calculate(
                DriveConstants.steerMotorRotations(state[i].azimuthRotations()), SUB_STEP, rail);
      }
      state = sim.update(driveVolts, steerVolts, SUB_STEP);
    }
  }
}
