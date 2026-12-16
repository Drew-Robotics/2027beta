// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.Constants;
import first.robot.DriveConstants;
import first.robot.FieldConstants;
import first.robot.HolonomicPathFollower;
import first.robot.PlannedPath;
import first.robot.PoseEstimator;
import first.robot.TrajectoryLoader;
import first.robot.sim.OnboardLoopSim;
import first.robot.sim.SimModuleState;
import first.robot.sim.SwerveDriveSim;
import first.robot.sim.SwerveSimConfig;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

// The whole autonomous loop, with no HAL and no vendor type in it: follower to field-relative
// velocities to kinematics to module voltages to the plant to a pose and back into the follower.
// The cross-track number asserted here is the one the field diagnostic reports, so a regression
// looks the same in CI as it does on a field.
class PathFollowingTest {
  private static final int MODULES = 4;
  private static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS = (int) Math.round(LOOP / SUB_STEP);

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.simConfig().moduleLocations());
  // A drive base's centre of mass, low enough that a launch or a stop at the current limit moves
  // too little load to slip a wheel. At the robot's own placeholder it does (see
  // SwerveDriveSimTest.hardBrakingMovesTheLoadOntoTheFrontWheels), and slip is not what this
  // class measures.
  private final SwerveDriveSim physics =
      new SwerveDriveSim(DriveConstants.simConfig().withChassis(lowCentreOfMass()));
  private final OnboardLoopSim[] driveLoops = new OnboardLoopSim[MODULES];
  private final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];

  private MockTelemetryBackend backend;
  private TelemetryTable log;
  private double now;
  private PoseEstimator odometry;
  private boolean[] slipping = new boolean[MODULES];
  private final List<boolean[]> slipped = new ArrayList<>();
  private final List<boolean[]> flagged = new ArrayList<>();
  private final List<double[]> residuals = new ArrayList<>();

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
    // The mock backend retains what it is handed and HolonomicSample's fields are public, so every
    // setpoint write warns here. The robot's backends serialise on the spot and do not.
    TelemetryRegistry.setReportWarning((path, message) -> {});
  }

  @AfterEach
  void tearDown() {
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
  }

  // Straight and square to the field, so every metre of error is a metre of lag and the cross-track
  // number measures only what it claims to.
  @Test
  void aStraightPathIsDrivenWithinAWheelsWidthOfItself() {
    drive("StraightAhead", Meters.of(0.08), Degrees.of(1), Seconds.of(1.5));
  }

  // Heading and translation change together, which is where a robot-relative follower and a dropped
  // centripetal term both show up.
  @Test
  void aPathThatTurnsWhileItTranslatesIsDrivenTheSameWay() {
    drive("SweepLeft", Meters.of(0.05), Degrees.of(2), Seconds.of(2));
  }

  // The same manoeuvre reflected, which a symmetric drive base tracks exactly as well — so the
  // numbers are the drawn path's. A mirror that carried omega or the wheel forces through
  // unmirrored would drive with the drawn path's turn against the reflected path's heading.
  @Test
  void theMirrorOfThatPathIsDrivenTheSameWay() {
    drive(
        FieldConstants.mirror(load("SweepLeft")),
        "SweepLeft mirrored",
        Meters.of(0.05),
        Degrees.of(2),
        Seconds.of(2));
  }

  // Three full turns through a figure eight, planned at the current limit: what one kA for every
  // wheel cannot follow, and the planner's own wheel forces can.
  @Test
  void aFigureEightThatSpinsThroughoutIsDrivenTheSameWay() {
    drive("FigureEight", Meters.of(0.08), Degrees.of(5), Seconds.of(2));
  }

  // The wheels hold their grip all the way round, so a wheel the odometry leaves out is a false
  // alarm. The quiet residuals printed here are what SLIP_RESIDUAL_LIMIT was set against.
  @Test
  void noWheelIsFlaggedAsSlippingOnAFigureEightThatKeepsItsGrip() {
    drive("FigureEight", Meters.of(0.08), Degrees.of(5), Seconds.of(2));

    var quiet = new ArrayList<Double>();
    for (int cycle = 0; cycle < flagged.size(); cycle++) {
      for (int i = 0; i < MODULES; i++) {
        if (slipped.get(cycle)[i]) {
          continue;
        }
        quiet.add(residuals.get(cycle)[i]);
        assertTrue(!flagged.get(cycle)[i], "module " + i + " flagged at cycle " + cycle);
      }
    }
    quiet.sort(null);
    System.out.printf(
        "FigureEight residual without slip over %d samples: p99 %.4f m/s, p99.9 %.4f m/s, max"
            + " %.4f m/s%n",
        quiet.size(),
        quiet.get((int) (quiet.size() * 0.99)),
        quiet.get((int) (quiet.size() * 0.999)),
        quiet.getLast());
  }

  private void drive(String pathName, Distance maxTrackError, Angle maxHeadingError, Time margin) {
    drive(load(pathName), pathName, maxTrackError, maxHeadingError, margin);
  }

  private void drive(
      PlannedPath path,
      String pathName,
      Distance maxTrackError,
      Angle maxHeadingError,
      Time margin) {
    var trajectory = path.trajectory();
    physics.resetPose(trajectory.start().pose);
    align(Drive.startAngles(kinematics, path));

    double started = now;
    var follower =
        new HolonomicPathFollower(
            path,
            () -> physics.truePose().toPose2d(),
            this::measuredFieldVelocity,
            () -> now,
            DriveConstants.PATH_FOLLOWER,
            log);

    double worstAlongTrack = 0;
    double worstCrossTrack = 0;
    double worstHeadingError = 0;
    boolean paused = false;
    double deadline = started + trajectory.duration() + margin.in(Seconds);
    odometry =
        new PoseEstimator(
            kinematics, gyroHeading(), modulePositions(), trajectory.start().pose, log);
    while (!follower.isFinished() && now < deadline) {
      Arrays.fill(slipping, false);
      step(follower);
      now += LOOP;
      paused |= follower.isPaused();
      odometry.odometryUpdate(gyroHeading(), modulePositions());
      odometry.log();
      slipped.add(slipping.clone());
      flagged.add(backend.getLastValue("/Odometry/ModuleSlipDetected", boolean[].class));
      residuals.add(backend.getLastValue("/Odometry/ModuleResidual", double[].class));
      worstAlongTrack = Math.max(worstAlongTrack, Math.abs(last("/AlongTrackError")));
      worstCrossTrack = Math.max(worstCrossTrack, Math.abs(last("/CrossTrackError")));
      worstHeadingError = Math.max(worstHeadingError, Math.abs(last("/HeadingError")));
    }

    assertTrue(
        follower.isFinished(),
        pathName + " was still not done " + now + " s in, against a deadline of " + deadline);
    assertFalse(follower.timedOut(), pathName + " timed out");
    assertFalse(paused, pathName + " paused its clock on a clean run");
    assertTrue(
        worstAlongTrack <= maxTrackError.in(Meters),
        pathName + " ran " + worstAlongTrack + " m behind or ahead of the path at its worst");
    assertTrue(
        worstCrossTrack <= maxTrackError.in(Meters),
        pathName + " ran " + worstCrossTrack + " m off the path at its worst");
    assertTrue(
        worstHeadingError <= maxHeadingError.in(Radians),
        pathName + " ran " + worstHeadingError + " rad off the path's heading at its worst");
  }

  // Held still for a second just before the bend, as a defender would. Paused, the follower waits
  // on the bend and drives it once let go; unpaused, its setpoint has gone round the corner and the
  // robot is pulled across the inside of it.
  @Test
  void aRobotHeldBeforeTheBendDrivesTheBendOnceLetGo() {
    var held = driveHeld(DriveConstants.PATH_FOLLOWER);

    assertTrue(held.paused(), "holding the robot never paused the path");
    // One pause of 1.17 s. Before the clock ramped back in, the setpoint left a robot at rest
    // behind it and the same hold took five pauses and 1.77 s.
    assertEquals(1, held.pauses(), "the robot paused again after it was let go");
    assertTrue(held.pausedSeconds() < 1.25, "the hold cost " + held.pausedSeconds() + " s paused");
    assertTrue(held.finished(), "a held robot never finished the path");
    assertFalse(held.timedOut(), "a held robot timed out");
    assertTrue(
        held.worstOffPathAfterResume() < 0.15,
        "after letting go, the robot ran " + held.worstOffPathAfterResume() + " m off the path");
  }

  @Test
  void withoutThePauseTheSameRobotCutsTheCorner() {
    var held = driveHeld(DriveConstants.PATH_FOLLOWER.withPause(HolonomicPathFollower.Pause.NEVER));

    assertTrue(
        held.worstOffPath() > 0.5,
        "an unpaused follower stayed within " + held.worstOffPath() + " m of the path");
  }

  private record HeldRun(
      boolean finished,
      boolean timedOut,
      boolean paused,
      int pauses,
      double pausedSeconds,
      double worstOffPath,
      double worstOffPathAfterResume) {}

  private static final double HOLD_FROM = 0.4;
  private static final double HOLD_FOR = 1.0;
  // Newtons per metre per second, and newtons: a defender that gives at two centimetres a second
  // under everything the drive can push with, and stops no harder than this chassis can take
  // without tipping.
  private static final double HOLD_DAMPING = 20_000;
  private static final double HOLD_MAX = 1_000;

  private HeldRun driveHeld(HolonomicPathFollower.Config config) {
    var path = load("SweepLeft");
    var trajectory = path.trajectory();
    physics.resetPose(trajectory.start().pose);
    align(Drive.startAngles(kinematics, path));

    double started = now;
    var follower =
        new HolonomicPathFollower(
            path,
            () -> physics.truePose().toPose2d(),
            this::measuredFieldVelocity,
            () -> now,
            config,
            log);
    var planned = follower.plannedPath();

    boolean held = false;
    boolean paused = false;
    int pauses = 0;
    boolean released = false;
    boolean resumed = false;
    double worstOffPath = 0;
    double worstOffPathAfterResume = 0;
    double deadline = started + trajectory.duration() + 10;
    while (!follower.isFinished() && now < deadline) {
      double heldFor = now - started - HOLD_FROM;
      if (heldFor >= 0 && heldFor < HOLD_FOR) {
        hold();
        held = true;
      } else if (held) {
        released = true;
      }
      step(follower);
      now += LOOP;
      if (follower.isPaused() && !paused) {
        pauses++;
      }
      paused = follower.isPaused();
      resumed |= released && !follower.isPaused();
      double offPath = distanceFrom(planned, physics.truePose().toPose2d().getTranslation());
      worstOffPath = Math.max(worstOffPath, offPath);
      if (resumed) {
        worstOffPathAfterResume = Math.max(worstOffPathAfterResume, offPath);
      }
    }
    return new HeldRun(
        follower.isFinished(),
        follower.timedOut(),
        pauses > 0,
        pauses,
        last("/PausedSeconds"),
        worstOffPath,
        worstOffPathAfterResume);
  }

  private void hold() {
    var velocity = physics.trueVelocity();
    var heading = physics.truePose().toPose2d().getRotation();
    var fieldVelocity = new Translation2d(velocity.vx, velocity.vy).rotateBy(heading);
    var force = fieldVelocity.times(-HOLD_DAMPING);
    if (force.getNorm() > HOLD_MAX) {
      force = force.times(HOLD_MAX / force.getNorm());
    }
    physics.applyExternalForce(force.getX(), force.getY(), LOOP);
  }

  // To the nearest point on the polyline through the planned poses, not the nearest pose: the
  // samples are up to 0.13 m apart at speed.
  private static double distanceFrom(Pose2d[] planned, Translation2d point) {
    double nearest = Double.POSITIVE_INFINITY;
    for (int i = 0; i + 1 < planned.length; i++) {
      var a = planned[i].getTranslation();
      var ab = planned[i + 1].getTranslation().minus(a);
      double lengthSquared = ab.getSquaredNorm();
      double t = lengthSquared == 0 ? 0 : Math.clamp(point.minus(a).dot(ab) / lengthSquared, 0, 1);
      nearest = Math.min(nearest, a.plus(ab.times(t)).getDistance(point));
    }
    return nearest;
  }

  private double last(String name) {
    return backend.getLastValue(name, Double.class);
  }

  // What Drive does before a path's clock starts: the modules are pointed along its first motion,
  // with the wheels held still.
  private void align(Rotation2d[] angles) {
    double deadline = now + DriveConstants.START_ALIGNMENT_TIMEOUT.in(Seconds);
    while (!aligned(angles) && now < deadline) {
      var state = physics.moduleStates();
      for (int i = 0; i < MODULES; i++) {
        var target = new SwerveModuleVelocity(0, angles[i]).optimize(state[i].azimuth());
        driveLoops[i].setSetpoint(0);
        steerLoops[i].setSetpoint(
            DriveConstants.steerSetpoint(
                DriveConstants.steerMotorRotations(state[i].azimuthRotations()), target.angle));
      }
      runLoops(new double[MODULES]);
      now += LOOP;
    }
  }

  private boolean aligned(Rotation2d[] angles) {
    var state = physics.moduleStates();
    for (int i = 0; i < MODULES; i++) {
      if (Math.abs(Drive.alignmentError(angles[i], state[i].azimuth()))
          > DriveConstants.START_ALIGNMENT_TOLERANCE.in(Degrees)) {
        return false;
      }
    }
    return true;
  }

  // Everything Drive does between a follower and the plant, with the SPARK-side loops modelled at
  // their own rate rather than at the robot's.
  private void step(HolonomicPathFollower follower) {
    var heading = physics.truePose().toPose2d().getRotation();
    var field = follower.nextFieldRelativeVelocities();
    var robotRelative = field.toRobotRelative(heading);
    var accelerations = follower.currentAcceleration().toRobotRelative(heading);

    var targets =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(robotRelative.discretize(LOOP)),
            DriveConstants.MAX_VELOCITY.in(MetersPerSecond));
    // The two-argument form: the one-argument overload hardcodes omega = 0 and drops the
    // centripetal term, which is most of the acceleration on the path that turns.
    var moduleAccelerations =
        kinematics.toSwerveModuleAccelerations(accelerations, robotRelative.omega);

    var state = physics.moduleStates();
    var feedforward = new double[MODULES];
    for (int i = 0; i < MODULES; i++) {
      var azimuth = state[i].azimuth();
      var desired = targets[i].optimize(azimuth).cosineScale(azimuth);
      var force = follower.currentWheelForce(i);
      feedforward[i] =
          DriveConstants.driveFeedforwardVolts(
              force.getX() * desired.angle.getCos() + force.getY() * desired.angle.getSin(),
              SwerveModule.accelerationAlong(moduleAccelerations[i], desired.angle));
      driveLoops[i].setSetpoint(desired.velocity / DriveConstants.DRIVE_VELOCITY_FACTOR);
      steerLoops[i].setSetpoint(
          DriveConstants.steerSetpoint(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), desired.angle));
    }
    runLoops(feedforward);
  }

  private void runLoops(double[] feedforward) {
    var state = physics.moduleStates();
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
      for (int i = 0; i < MODULES; i++) {
        slipping[i] |= state[i].slipping();
      }
    }
  }

  // What Drive hands the follower: the wheels' own measurement, in the field's frame.
  private ChassisVelocities measuredFieldVelocity() {
    var state = physics.moduleStates();
    var measured = new SwerveModuleVelocity[MODULES];
    for (int i = 0; i < MODULES; i++) {
      measured[i] =
          new SwerveModuleVelocity(
              state[i].wheelVelocityRadPerSec() * DriveConstants.WHEEL_RADIUS.in(Meters),
              state[i].azimuth());
    }
    return kinematics
        .toChassisVelocities(measured)
        .toFieldRelative(physics.truePose().toPose2d().getRotation());
  }

  // What the Pigeon reports on a flat floor: the model's own heading, widened.
  private Rotation3d gyroHeading() {
    return new Rotation3d(physics.truePose().toPose2d().getRotation());
  }

  private SwerveModulePosition[] modulePositions() {
    var state = physics.moduleStates();
    var positions = new SwerveModulePosition[MODULES];
    for (int i = 0; i < MODULES; i++) {
      positions[i] =
          new SwerveModulePosition(
              state[i].wheelPositionRad() * DriveConstants.WHEEL_RADIUS.in(Meters),
              state[i].azimuth());
    }
    return positions;
  }

  private static PlannedPath load(String pathName) {
    return new TrajectoryLoader(Filesystem.getDeployDirectory().toPath()).get(pathName);
  }

  // The drive loop closes in the units the device does, which is what makes the native gains
  // above the right ones to use.
  private static double driveRpm(SimModuleState state) {
    return state.wheelVelocityRadPerSec()
        * DriveConstants.WHEEL_RADIUS.in(Meters)
        / DriveConstants.DRIVE_VELOCITY_FACTOR;
  }

  private static SwerveSimConfig.Chassis lowCentreOfMass() {
    return DriveConstants.simConfig().chassis().withCentreOfMassHeight(Meters.of(0.10));
  }
}
