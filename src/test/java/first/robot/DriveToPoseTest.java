// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.sim.OnboardLoopSim;
import first.robot.sim.SimModuleState;
import first.robot.sim.SwerveDriveSim;
import java.util.ArrayList;
import java.util.List;
import java.util.function.UnaryOperator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The drive-to-pose controller closing the loop through the Jolt plant, the way Drive does it,
// and scored on the true pose. The plant is deterministic, so every start is a fixed seed.
class DriveToPoseTest {
  private static final int MODULES = 4;
  private static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS = (int) Math.round(LOOP / SUB_STEP);
  private static final double REACH_METERS = 0.02;
  private static final double REACH_RADIANS = Math.toRadians(1);
  private static final double OVERSHOOT_METERS = 0.01;
  private static final double MARGIN_SECONDS = 0.5;
  private static final double HOLD_SECONDS = 1.0;
  private static final DriveToPoseController.Config CONFIG = DriveConstants.DRIVE_TO_POSE;

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.simConfig().moduleLocations());
  // Low, as in PathFollowingTest: slip is not what this class measures.
  private final SwerveDriveSim physics =
      new SwerveDriveSim(
          DriveConstants.simConfig()
              .withChassis(
                  DriveConstants.simConfig().chassis().withCentreOfMassHeight(Meters.of(0.10))));
  private final OnboardLoopSim[] driveLoops = new OnboardLoopSim[MODULES];
  private final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];

  private MockTelemetryBackend backend;
  private TelemetryTable log;
  private double now;

  @BeforeEach
  void setUp() {
    var gains = DriveConstants.onboardGains(DriveConstants.SIM_GAINS);
    for (int i = 0; i < MODULES; i++) {
      driveLoops[i] =
          OnboardLoopSim.velocity(gains.drive().kP(), gains.drive().kS(), gains.drive().kV());
      steerLoops[i] =
          OnboardLoopSim.position(gains.steer().kP(), gains.steer().kD(), gains.steer().dFilter());
    }
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    backend = new MockTelemetryBackend();
    log = new TelemetryTable(backend);
    TelemetryRegistry.setReportWarning((path, message) -> {});
  }

  @AfterEach
  void tearDown() {
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
  }

  @Test
  void fromRestThreeMetresAway() {
    var run = approach(new ChassisVelocities(), start -> ahead(start, 3, Rotation2d.ZERO));
    run.assertReachedAndSettled();
  }

  @Test
  void movingTowardTheTargetAtTwoMetresPerSecond() {
    var run = approach(new ChassisVelocities(2, 0, 0), start -> ahead(start, 2.5, Rotation2d.ZERO));
    run.assertReachedAndSettled();
  }

  // The profile is seeded with the velocity away from the target rather than dropping it, so the
  // robot brakes, turns round and comes back on one plan.
  @Test
  void movingAwayFromTheTargetAtOneAndAHalfMetresPerSecond() {
    var run =
        approach(new ChassisVelocities(-1.5, 0, 0), start -> ahead(start, 2, Rotation2d.ZERO));
    run.assertReachedAndSettled();
  }

  @Test
  void movingAcrossTheLineAtTwoMetresPerSecond() {
    var run = approach(new ChassisVelocities(0, 2, 0), start -> ahead(start, 2.5, Rotation2d.ZERO));
    run.assertReachedAndSettled();
  }

  @Test
  void facingTheWrongWay() {
    var run = approach(new ChassisVelocities(), start -> ahead(start, 2, Rotation2d.PI));
    run.assertReachedAndSettled();
  }

  // Settled with nothing pushing on it, the command is exactly zero every loop rather than a
  // correction that flickers on and off.
  @Test
  void atRestWithinToleranceTheCommandIsExactlyZero() {
    var run = approach(new ChassisVelocities(), start -> ahead(start, 1, Rotation2d.ZERO));
    run.assertReachedAndSettled();
    for (var command : run.commandsAfterSettling) {
      assertEquals(new ChassisVelocities(), command, "commanded " + command + " while settled");
    }
  }

  // Odometry thought the robot was 10 cm and 3 degrees from where it was, and a camera frame
  // corrects it mid-move. The profile carries on from its own setpoint, so the correction moves
  // the error and not the plan, and the command steps by the feedback on that error alone.
  @Test
  void aVisionCorrectionMidMoveMovesTheErrorAndNotTheProfile() {
    var jump = new Transform2d(new Translation2d(0.06, 0.08), Rotation2d.fromDegrees(3));
    double correctAt = 0.6;
    var run =
        approach(
            new ChassisVelocities(),
            start -> ahead(start, 3, Rotation2d.fromDegrees(30)),
            (truth, t) -> t < correctAt ? truth.plus(jump) : truth);
    run.assertReachedAndSettled();

    int at = run.loopAt(correctAt);
    var before = run.commands.get(at - 1);
    var after = run.commands.get(at);
    double translationStep =
        Math.hypot(after.vx - before.vx, after.vy - before.vy)
            // What the profile itself changes in one loop.
            - CONFIG.translation().maxAcceleration().in(MetersPerSecondPerSecond) * LOOP;
    double jumpMeters = jump.getTranslation().getNorm();
    assertTrue(
        translationStep <= CONFIG.translation().kP() * jumpMeters + 1e-6,
        "the command stepped by " + translationStep + " m/s on a " + jumpMeters + " m correction");
    double omegaStep =
        Math.abs(after.omega - before.omega)
            - CONFIG.heading().maxAcceleration().in(RadiansPerSecondPerSecond) * LOOP;
    assertTrue(
        omegaStep <= CONFIG.heading().kP() * jump.getRotation().getRadians() + 1e-6,
        "omega stepped by " + omegaStep + " rad/s on a 3 degree correction");

    double setpointStep =
        Math.abs(run.setpointDistances.get(at) - run.setpointDistances.get(at - 1));
    assertTrue(
        setpointStep <= CONFIG.translation().maxVelocity().in(MetersPerSecond) * LOOP + 1e-6,
        "the profile setpoint jumped " + setpointStep + " m, so the correction re-seeded it");
  }

  // An estimate that jumps past the reset error, as a vision correction can, is a new plan, and
  // the timeout is counted against that plan.
  @Test
  void aReseedLateInThePlanPushesTheTimeoutBack() {
    var controller = new DriveToPoseController(CONFIG, () -> now, log);
    var target = new Pose2d(0.5, 0, Rotation2d.ZERO);
    var far = new Pose2d(-2.5, 0, Rotation2d.ZERO);
    controller.calculate(Pose2d.ZERO, new ChassisVelocities(), target);
    double firstDeadline = controller.profileSeconds() + CONFIG.timeoutMargin().in(Seconds);

    now = firstDeadline - 0.05;
    controller.calculate(far, new ChassisVelocities(), target);
    now = firstDeadline + 0.05;
    controller.calculate(far, new ChassisVelocities(), target);

    assertTrue(!controller.timedOut(), "timed out on the plan the reseed replaced");
  }

  private interface Estimate {
    Pose2d of(Pose2d truth, double seconds);
  }

  // Along field +x from wherever the run-up left the robot.
  private static Pose2d ahead(Pose2d start, double along, Rotation2d turn) {
    return new Pose2d(
        start.getTranslation().plus(new Translation2d(along, 0)), start.getRotation().plus(turn));
  }

  private Run approach(ChassisVelocities fieldVelocity, UnaryOperator<Pose2d> target) {
    return approach(fieldVelocity, target, (truth, t) -> truth);
  }

  // Brings the plant up to the starting velocity, then hands it to the controller with the target
  // placed relative to wherever the run-up left it.
  private Run approach(
      ChassisVelocities fieldVelocity, UnaryOperator<Pose2d> targetFrom, Estimate estimate) {
    physics.resetPose(new Pose2d());
    runUp(fieldVelocity);

    var start = truePose();
    var goal = targetFrom.apply(start);
    var line = goal.getTranslation().minus(start.getTranslation());
    var lineUnit = line.div(line.getNorm());

    double started = now;
    var controller = new DriveToPoseController(CONFIG, () -> now, log);
    var run = new Run(goal, lineUnit);
    double deadline = Double.POSITIVE_INFINITY;
    double settledAt = Double.NaN;
    while (now < deadline) {
      double t = now - started;
      var truth = truePose();
      var seen = estimate.of(truth, t);
      var measured = measuredVelocities().toFieldRelative(seen.getRotation());
      var output = controller.calculate(seen, measured, goal);
      if (deadline == Double.POSITIVE_INFINITY) {
        deadline = started + controller.profileSeconds() + MARGIN_SECONDS + HOLD_SECONDS;
        run.reachBy = controller.profileSeconds() + MARGIN_SECONDS;
      }
      run.record(t, truth, output.velocities(), lastDouble("/Distance"));
      if (Double.isNaN(settledAt) && controller.isSettled()) {
        settledAt = t;
      }
      if (!Double.isNaN(settledAt)) {
        run.commandsAfterSettling.add(output.velocities());
      }
      step(output.velocities(), output.accelerations(), seen.getRotation());
      now += LOOP;
    }
    run.settledAt = settledAt;
    return run;
  }

  private void runUp(ChassisVelocities fieldVelocity) {
    double speed = Math.hypot(fieldVelocity.vx, fieldVelocity.vy);
    if (speed == 0) {
      return;
    }
    double end = now + 1.5;
    while (now < end) {
      var heading = truePose().getRotation();
      step(fieldVelocity, new ChassisAccelerations(), heading);
      now += LOOP;
    }
  }

  private Pose2d truePose() {
    return physics.truePose().toPose2d();
  }

  private ChassisVelocities measuredVelocities() {
    var state = physics.moduleStates();
    var measured = new SwerveModuleVelocity[MODULES];
    for (int i = 0; i < MODULES; i++) {
      measured[i] =
          new SwerveModuleVelocity(
              state[i].wheelVelocityRadPerSec() * DriveConstants.WHEEL_RADIUS.in(Meters),
              state[i].azimuth());
    }
    return kinematics.toChassisVelocities(measured);
  }

  private double lastDouble(String name) {
    Double value = backend.getLastValue(name, Double.class);
    return value == null ? Double.NaN : value;
  }

  // What Drive does with a field-relative command: robot-relative in the estimator's heading,
  // kinematics, the acceleration as kA through the two-argument form, and no wheel forces.
  private void step(
      ChassisVelocities field, ChassisAccelerations fieldAccelerations, Rotation2d heading) {
    var robotRelative = field.toRobotRelative(heading);
    var accelerations = fieldAccelerations.toRobotRelative(heading);
    var targets =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(robotRelative.discretize(LOOP)),
            DriveConstants.MAX_VELOCITY.in(MetersPerSecond));
    var moduleAccelerations =
        kinematics.toSwerveModuleAccelerations(accelerations, robotRelative.omega);

    var state = physics.moduleStates();
    var feedforward = new double[MODULES];
    for (int i = 0; i < MODULES; i++) {
      var azimuth = state[i].azimuth();
      var desired = targets[i].optimize(azimuth).cosineScale(azimuth);
      double along =
          moduleAccelerations[i].acceleration
              * moduleAccelerations[i].angle.minus(desired.angle).getCos();
      feedforward[i] =
          DriveConstants.driveFeedforwardVolts(
              along * DriveConstants.ROBOT_MASS.in(Kilograms) / MODULES, along);
      driveLoops[i].setSetpoint(desired.velocity / DriveConstants.DRIVE_VELOCITY_FACTOR);
      steerLoops[i].setSetpoint(
          DriveConstants.steerSetpoint(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), desired.angle));
    }

    var driveVolts = new double[MODULES];
    var steerVolts = new double[MODULES];
    for (int substep = 0; substep < SUB_STEPS; substep++) {
      double rail = physics.batteryVoltage().in(Volts);
      for (int i = 0; i < MODULES; i++) {
        driveVolts[i] =
            driveLoops[i].calculate(driveRpm(state[i]), SUB_STEP, rail) + feedforward[i];
        steerVolts[i] =
            steerLoops[i].calculate(
                DriveConstants.steerMotorRotations(state[i].azimuthRotations()), SUB_STEP, rail);
      }
      state = physics.update(driveVolts, steerVolts, SUB_STEP);
    }
  }

  private static double driveRpm(SimModuleState state) {
    return state.wheelVelocityRadPerSec()
        * DriveConstants.WHEEL_RADIUS.in(Meters)
        / DriveConstants.DRIVE_VELOCITY_FACTOR;
  }

  private static final class Run {
    final Pose2d goal;
    final Translation2d lineUnit;
    final List<Double> times = new ArrayList<>();
    final List<ChassisVelocities> commands = new ArrayList<>();
    final List<ChassisVelocities> commandsAfterSettling = new ArrayList<>();
    final List<Double> setpointDistances = new ArrayList<>();
    double reachBy;
    double settledAt;
    double reachedAt = Double.NaN;
    // The first loop after which the true pose never again left the reach.
    double stayedFrom = Double.NaN;
    double worstOvershoot;
    double lastSignedError = Double.NaN;
    int signChangesInTolerance;
    double finalDistance;
    double finalHeading;

    Run(Pose2d goal, Translation2d lineUnit) {
      this.goal = goal;
      this.lineUnit = lineUnit;
    }

    void record(double t, Pose2d truth, ChassisVelocities command, double setpointDistance) {
      times.add(t);
      commands.add(command);
      setpointDistances.add(setpointDistance);

      var error = truth.getTranslation().minus(goal.getTranslation());
      // Positive past the target, along the line the robot started on.
      double along = error.getX() * lineUnit.getX() + error.getY() * lineUnit.getY();
      worstOvershoot = Math.max(worstOvershoot, along);
      finalDistance = error.getNorm();
      finalHeading = Math.abs(truth.getRotation().minus(goal.getRotation()).getRadians());

      if (Double.isNaN(reachedAt) && finalDistance <= REACH_METERS) {
        reachedAt = t;
      }
      boolean within = finalDistance <= REACH_METERS && finalHeading <= REACH_RADIANS;
      if (!within) {
        stayedFrom = Double.NaN;
      } else if (Double.isNaN(stayedFrom)) {
        stayedFrom = t;
      }
      if (!Double.isNaN(reachedAt)) {
        if (!Double.isNaN(lastSignedError) && Math.signum(along) * lastSignedError < 0) {
          signChangesInTolerance++;
        }
        if (along != 0) {
          lastSignedError = Math.signum(along);
        }
      }
    }

    int loopAt(double seconds) {
      for (int i = 0; i < times.size(); i++) {
        if (times.get(i) >= seconds) {
          return i;
        }
      }
      throw new IllegalArgumentException("the run ended before " + seconds + " s");
    }

    void assertReachedAndSettled() {
      assertTrue(
          !Double.isNaN(stayedFrom) && stayedFrom <= reachBy,
          "within 2 cm and 1 degree of the target for good from "
              + stayedFrom
              + " s, against a profile-plus-margin of "
              + reachBy
              + " s; ended "
              + finalDistance
              + " m and "
              + Math.toDegrees(finalHeading)
              + " degrees off");
      assertTrue(!Double.isNaN(settledAt), "the controller never reported itself settled");
      assertTrue(
          worstOvershoot <= OVERSHOOT_METERS,
          "overshot the target by " + worstOvershoot + " m along the line");
      assertTrue(
          signChangesInTolerance <= 1,
          "crossed the target " + signChangesInTolerance + " times after first reaching it");
    }
  }
}
