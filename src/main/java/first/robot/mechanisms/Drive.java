// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.revrobotics.sim.SparkAnalogSensorSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import first.robot.CollisionModelFile;
import first.robot.Constants;
import first.robot.DriveConstants;
import first.robot.DriveConstants.DriveConfig;
import first.robot.DriveConstants.ModuleGains;
import first.robot.DriveConstants.SwerveModuleConfig;
import first.robot.DriveToPoseController;
import first.robot.FieldConstants;
import first.robot.Hardware;
import first.robot.HolonomicPathFollower;
import first.robot.PlannedPath;
import first.robot.sim.CameraView;
import first.robot.sim.OnboardLoopSim;
import first.robot.sim.SwerveDriveSim;
import first.robot.sim.TagSighting;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.BiFunction;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.fields.FieldTag;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.function.BooleanConsumer;

public class Drive implements Mechanism {
  private static final int MODULES = 4;
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS =
      (int) Math.round(Constants.LOOP_PERIOD.in(Seconds) / SUB_STEP);
  private static final int PHOENIX_ATTEMPTS = 5;
  // The step the sim Pigeon's yaw moves in: 360/2^17 degrees.
  private static final double PIGEON_YAW_LSB = 2 * Math.PI / (1 << 17);

  private record GyroSample(Angle yaw, Angle pitch, Angle roll, AngularVelocity yawRate) {
    static final GyroSample ZERO =
        new GyroSample(Radians.zero(), Radians.zero(), Radians.zero(), RadiansPerSecond.zero());
  }

  private final SwerveModule[] modules = new SwerveModule[MODULES];
  private final SwerveDriveKinematics kinematics;
  private final Pigeon2 gyro;
  private final Function<String, PlannedPath> paths;
  private final Supplier<Pose2d> pose;
  private final TelemetryTable chassisLog;
  private final TelemetryTable moduleLog;
  private final TelemetryTable odometryLog;
  private final TelemetryTable followingLog;
  private final TelemetryTable driveToPoseLog;
  private final TelemetryTable alignmentLog;
  private final TelemetryTable characterisationLog;
  private final TelemetryTable autoLog;
  private final TelemetryTable simLog;
  private final TelemetryTable headingHoldLog;
  private final Scheduler scheduler;
  private final SysIdRoutine driveCharacterisation;
  private final SysIdRoutine steerCharacterisation;
  private final SysIdRoutine rotationCharacterisation;
  private final Rotation2d[] spinAzimuths = new Rotation2d[MODULES];
  private final TimeInterpolatableBuffer<Double> yawRateHistory =
      TimeInterpolatableBuffer.createDoubleBuffer(DriveConstants.ESTIMATOR_BUFFER.in(Seconds));

  private ChassisVelocities desiredVelocities = new ChassisVelocities();
  private ModuleGains gains;
  private boolean pathTimedOut;
  private boolean driveToPoseTimedOut;
  private String alignmentPath = "";
  private boolean alignmentMirrored;
  private Rotation2d[] alignmentAngles;

  // The vendor plumbing, and the one place in this project allowed to be saturated with it.
  // Everything it drives is in first.robot.sim, which imports no vendor type at all.
  private final SwerveDriveSim physics;
  private final OnboardLoopSim[] driveLoops = new OnboardLoopSim[MODULES];
  private final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];
  private final SparkRelativeEncoderSim[] driveEncoderSims = new SparkRelativeEncoderSim[MODULES];
  private final SparkRelativeEncoderSim[] steerEncoderSims = new SparkRelativeEncoderSim[MODULES];
  private final SparkAnalogSensorSim[] steerSensorSims = new SparkAnalogSensorSim[MODULES];
  private final SparkOutputSim[] driveOutputSims = new SparkOutputSim[MODULES];
  private final SparkOutputSim[] steerOutputSims = new SparkOutputSim[MODULES];
  private final Pigeon2SimState gyroSim;
  // What the sim gyro answers with: the last values updateSim wrote. The Pigeon's sim state
  // publishes on Phoenix's own wall-clock thread, so two reads in one loop could disagree.
  private GyroSample simGyro = GyroSample.ZERO;
  private Angle simDrift;
  private Angle simYaw;
  private Rotation2d lastTrueRotation;

  // paths is a lookup into a cache somebody else filled, and pose is a read-only view of
  // the estimate. Neither hands this class an estimator, so it still cannot reset pose and still
  // never learns cameras exist.
  public Drive(
      DriveConfig config,
      Function<String, PlannedPath> paths,
      Supplier<Pose2d> pose,
      TelemetryTable log,
      TelemetryTable autoLog,
      TelemetryTable simLog,
      Scheduler scheduler) {
    this.paths = paths;
    this.pose = pose;
    this.autoLog = autoLog;
    this.simLog = simLog;
    this.scheduler = scheduler;
    chassisLog = log.getTable("Chassis");
    moduleLog = log.getTable("Modules");
    odometryLog = log.getTable("Odometry");
    followingLog = log.getTable("Following");
    driveToPoseLog = log.getTable("DriveToPose");
    alignmentLog = log.getTable("StartAlignment");
    characterisationLog = log.getTable("Characterisation");
    headingHoldLog = log.getTable("HeadingHold");

    gains = DriveConstants.gains();
    var corners = corners(config);
    for (int i = 0; i < MODULES; i++) {
      modules[i] = new SwerveModule(corners[i], gains, moduleLog.getTable(corners[i].name()));
    }
    kinematics =
        new SwerveDriveKinematics(
            Arrays.stream(corners).map(SwerveModuleConfig::location).toArray(Translation2d[]::new));

    gyro = new Pigeon2(config.gyroId(), new CANBus(Constants.CAN_BUS));
    Hardware.configurePhoenix(
        "SwerveGyro", () -> gyro.getConfigurator().apply(new Pigeon2Configuration()));
    // Every one of these publishes below the loop rate at its Phoenix default — the yaw rate at
    // 10 Hz — so odometry unraised reads the same frame several times over and counts the repeats
    // as new information.
    Hardware.configurePhoenix(
        "SwerveGyroSignals",
        () ->
            BaseStatusSignal.setUpdateFrequencyForAll(
                Constants.LOOP_PERIOD.asFrequency(),
                gyro.getYaw(),
                gyro.getPitch(),
                gyro.getRoll(),
                gyro.getAngularVelocityZWorld()));

    // The azimuths of a pure spin, which are fixed by the module locations. Taken from the
    // kinematics rather than written out as four angles, so they cannot disagree with it.
    var spin = kinematics.toSwerveModuleVelocities(new ChassisVelocities(0, 0, 1));
    for (int i = 0; i < MODULES; i++) {
      spinAzimuths[i] = spin[i].angle;
    }

    // Three routines and three log names: SysIdRoutineLog names every entry after the routine's,
    // so one name shared would append three mechanisms' data into one set of columns.
    driveCharacterisation =
        new SysIdRoutine(
            SysIdRoutine.Config.useDataLog(
                DriveConstants.DRIVE_RAMP_RATE,
                DriveConstants.DRIVE_STEP_VOLTAGE,
                DriveConstants.CHARACTERISATION_TIMEOUT),
            new SysIdRoutine.SysIdMechanism(
                this::characteriseDrive, this::logDriveRamp, this, "drive"));
    steerCharacterisation =
        new SysIdRoutine(
            SysIdRoutine.Config.useDataLog(
                DriveConstants.STEER_RAMP_RATE,
                DriveConstants.STEER_STEP_VOLTAGE,
                DriveConstants.CHARACTERISATION_TIMEOUT),
            new SysIdRoutine.SysIdMechanism(
                this::characteriseSteer, this::logSteerRamp, this, "steer"));
    rotationCharacterisation =
        new SysIdRoutine(
            SysIdRoutine.Config.useDataLog(
                DriveConstants.ROTATION_RAMP_RATE,
                DriveConstants.ROTATION_STEP_VOLTAGE,
                DriveConstants.CHARACTERISATION_TIMEOUT),
            new SysIdRoutine.SysIdMechanism(
                this::characteriseRotation, this::logRotationRamp, this, "rotation"));

    if (RobotBase.isSimulation()) {
      physics =
          new SwerveDriveSim(
              DriveConstants.simConfig()
                  .withField(
                      CollisionModelFile.read(
                          Filesystem.getDeployDirectory()
                              .toPath()
                              .resolve(FieldConstants.COLLISION_MODEL))));
      physics.resetPose(
          new Pose2d(0, 0, FieldConstants.facingAwayFromDriver(FieldConstants.onRed())));
      gyroSim = gyro.getSimState();
      simGyro = GyroSample.ZERO;
      simDrift = Radians.zero();
      simYaw = Radians.zero();
      lastTrueRotation = physics.truePose().toPose2d().getRotation();
      buildLoops(gains);
      for (int i = 0; i < MODULES; i++) {
        // Built below the SPARK it names: a sensor sim whose device does not resolve drops every
        // write, and the mechanism's encoders then read zero forever with nothing thrown.
        driveEncoderSims[i] = new SparkRelativeEncoderSim(modules[i].getDriveMotor());
        steerEncoderSims[i] = new SparkRelativeEncoderSim(modules[i].getSteerMotor());
        steerSensorSims[i] = new SparkAnalogSensorSim(modules[i].getSteerMotor());
        driveOutputSims[i] = new SparkOutputSim(modules[i].getDriveMotor());
        steerOutputSims[i] = new SparkOutputSim(modules[i].getSteerMotor());
      }
    } else {
      physics = null;
      gyroSim = null;
    }
  }

  // The device closes in native units, so the model of it is built from the native gains and
  // measured in RPM and motor rotations.
  private void buildLoops(ModuleGains moduleGains) {
    var onboard = DriveConstants.onboardGains(moduleGains);
    for (int i = 0; i < MODULES; i++) {
      driveLoops[i] =
          OnboardLoopSim.velocity(onboard.drive().kP(), onboard.drive().kS(), onboard.drive().kV());
      steerLoops[i] =
          OnboardLoopSim.position(
              onboard.steer().kP(), onboard.steer().kD(), onboard.steer().dFilter());
    }
  }

  private static SwerveModuleConfig[] corners(DriveConfig config) {
    return new SwerveModuleConfig[] {
      config.frontLeft(), config.frontRight(), config.backLeft(), config.backRight()
    };
  }

  @Override
  public Scheduler getRegisteredScheduler() {
    return scheduler;
  }

  @Override
  public Command idle() {
    return runRepeatedly(this::stopModules)
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive.Idle");
  }

  public Command driveRobotRelative(Supplier<ChassisVelocities> velocities) {
    return robotRelative(velocities, this::setVelocities).named("Drive.DriveRobotRelative");
  }

  public Command followPath(String pathName) {
    return run(coroutine -> {
          var path = paths.apply(pathName);
          // A timeout left over from the previous path is indistinguishable from this one's until
          // this one is over.
          pathTimedOut = false;
          followingLog.log("TimedOut", false);

          // Before the path's clock starts. Already aligned, this costs no loop at all.
          var startAngles = startAngles(path);
          var aligning = Timer.createStarted();
          while (!aligned(startAngles)
              && !aligning.hasElapsed(DriveConstants.START_ALIGNMENT_TIMEOUT)) {
            point(startAngles);
            coroutine.yield();
          }

          var follower =
              new HolonomicPathFollower(
                  path,
                  pose,
                  () -> getMeasuredVelocities().toFieldRelative(pose.get().getRotation()),
                  Timer::getTimestamp,
                  DriveConstants.PATH_FOLLOWER,
                  followingLog);
          autoLog.log("PlannedPath", follower.plannedPath(), Pose2d.struct);

          coroutine.fork(drivePlanned(follower));
          coroutine.waitUntil(follower::isFinished);
          pathTimedOut = follower.timedOut();
          followingLog.log("TimedOut", pathTimedOut);
        })
        .whenCanceled(this::stopModules)
        .named("Drive.FollowPath[" + pathName + "]");
  }

  // The estimator's heading, not the driver's. A follower whose error is measured against the
  // estimate has to be converted back in that same frame; driverControl stays off it so a driver's
  // forward does not jump when a vision update moves the estimate.
  private Command drivePlanned(HolonomicPathFollower follower) {
    return run(coroutine -> {
          while (true) {
            var heading = pose.get().getRotation();
            setClosedLoopTargets(
                follower.nextFieldRelativeVelocities().toRobotRelative(heading),
                follower.currentAcceleration().toRobotRelative(heading),
                (i, acceleration) -> follower.currentWheelForce(i));
            coroutine.yield();
          }
        })
        .whenCanceled(this::stopModules)
        .named("Drive.DrivePlanned");
  }

  // Robot-relative. The two-argument form, always: toWheelAccelerations hardcodes omega = 0 and
  // drops the centripetal term, which dominates during exactly the manoeuvres this is for.
  private void setClosedLoopTargets(
      ChassisVelocities velocities,
      ChassisAccelerations accelerations,
      BiFunction<Integer, SwerveModuleAcceleration, Translation2d> force) {
    var states = moduleTargets(velocities);
    var moduleAccelerations =
        kinematics.toSwerveModuleAccelerations(accelerations, velocities.omega);
    for (int i = 0; i < MODULES; i++) {
      modules[i].setTarget(
          states[i], moduleAccelerations[i], force.apply(i, moduleAccelerations[i]));
    }
  }

  // Drives to the pose and ends once it has settled there, or on a timeout, which it reports
  // through lastDriveToPoseTimedOut() rather than by throwing. Alliance flipping is the caller's.
  public Command driveToPose(Supplier<Pose2d> target) {
    return driveToPose(target, pose);
  }

  // Steered by another pose than the field's estimate, such as Robot.poseAgainst.
  public Command driveToPose(Supplier<Pose2d> target, Supplier<Pose2d> current) {
    return toPose(target, current, true).named("Drive.DriveToPose");
  }

  // The same, but holds the pose until cancelled: for a teleop whileTrue.
  public Command holdPose(Supplier<Pose2d> target) {
    return holdPose(target, pose);
  }

  public Command holdPose(Supplier<Pose2d> target, Supplier<Pose2d> current) {
    return toPose(target, current, false).named("Drive.HoldPose");
  }

  // Closed loop on the estimator's heading, like drivePlanned, even under a teleop binding: this
  // is a controller holding a pose, not a driver's stick (ADR 0017).
  private NeedsNameBuilderStage toPose(
      Supplier<Pose2d> target, Supplier<Pose2d> currentPose, boolean endWhenSettled) {
    return run(coroutine -> {
          driveToPoseTimedOut = false;
          driveToPoseLog.log("TimedOut", false);
          var controller =
              new DriveToPoseController(
                  DriveConstants.DRIVE_TO_POSE, Timer::getTimestamp, driveToPoseLog);
          boolean done = false;
          while (!done) {
            var current = currentPose.get();
            var heading = current.getRotation();
            var output =
                controller.calculate(
                    current, getMeasuredVelocities().toFieldRelative(heading), target.get());
            setClosedLoopTargets(
                output.velocities().toRobotRelative(heading),
                output.accelerations().toRobotRelative(heading),
                (i, acceleration) -> quarterMassForce(acceleration));
            boolean settled = controller.isSettled();
            driveToPoseTimedOut = endWhenSettled && !settled && controller.timedOut();
            done = endWhenSettled && (settled || driveToPoseTimedOut);
            coroutine.yield();
          }
          driveToPoseLog.log("TimedOut", driveToPoseTimedOut);
          stopModules();
        })
        .whenCanceled(this::stopModules);
  }

  // No planner ran, so there is no wheel force: each wheel is given a quarter of the robot to
  // accelerate, which is the one-kA-for-every-wheel model a profile assumes.
  private static Translation2d quarterMassForce(SwerveModuleAcceleration acceleration) {
    return new Translation2d(
        acceleration.acceleration * DriveConstants.ROBOT_MASS.in(Kilograms) / MODULES,
        acceleration.angle);
  }

  // Where each module points as the path first moves, robot-relative. The first sample is a
  // standstill and points nowhere, so this reads a little way in.
  private Rotation2d[] startAngles(PlannedPath path) {
    return startAngles(kinematics, path);
  }

  static Rotation2d[] startAngles(SwerveDriveKinematics kinematics, PlannedPath path) {
    var trajectory = path.trajectory();
    var moving =
        trajectory.sampleAt(
            Math.min(DriveConstants.START_ALIGNMENT_LOOK_AHEAD.in(Seconds), trajectory.duration()));
    var states =
        kinematics.toSwerveModuleVelocities(
            moving.velocity.toRobotRelative(trajectory.start().pose.getRotation()));
    var angles = new Rotation2d[MODULES];
    for (int i = 0; i < MODULES; i++) {
      angles[i] = states[i].angle;
    }
    return angles;
  }

  private void point(Rotation2d[] angles) {
    for (int i = 0; i < MODULES; i++) {
      modules[i].setTarget(new SwerveModuleVelocity(0, angles[i]));
    }
  }

  private boolean aligned(Rotation2d[] angles) {
    for (int i = 0; i < MODULES; i++) {
      if (Math.abs(alignmentError(angles[i], modules[i].getAngle()))
          > DriveConstants.START_ALIGNMENT_TOLERANCE.in(Degrees)) {
        return false;
      }
    }
    return true;
  }

  // Degrees to turn the module by, the short way. A wheel pointing the opposite way is as good,
  // because it is driven in reverse.
  static double alignmentError(Rotation2d target, Rotation2d actual) {
    double error = target.minus(actual).getDegrees();
    return error - 180 * Math.rint(error / 180);
  }

  // Puts the angles a path wants its modules started at on the dashboard, with how far each is
  // from it, so they can be turned by hand before the match. An empty name clears it.
  public void showStartAlignment(String pathName) {
    alignmentPath = pathName;
    alignmentAngles = null;
  }

  private void logStartAlignment() {
    alignmentLog.log("Path", alignmentPath);
    if (alignmentPath.isEmpty()) {
      alignmentLog.log("Aligned", false);
      return;
    }
    // The mirror reflects the angles, and it can be switched after the auto was selected.
    boolean mirrored = FieldConstants.MIRRORED.getAsBoolean();
    if (alignmentAngles == null || mirrored != alignmentMirrored) {
      alignmentAngles = startAngles(paths.apply(alignmentPath));
      alignmentMirrored = mirrored;
    }
    var targets = new double[MODULES];
    var errors = new double[MODULES];
    for (int i = 0; i < MODULES; i++) {
      double target = alignmentAngles[i].getDegrees();
      targets[i] = target - 180 * Math.rint(target / 180);
      errors[i] = alignmentError(alignmentAngles[i], modules[i].getAngle());
    }
    // Corner order: front left, front right, back left, back right.
    alignmentLog.log("TargetDegrees", targets);
    alignmentLog.log("TurnByDegrees", errors);
    alignmentLog.log("Aligned", aligned(alignmentAngles));
  }

  // The three routines below each run all four tests, quasistatic and dynamic, forward and
  // reverse. The analyser combines all four into one dataset and fits one model over it, so the
  // four are the measurement rather than four separate ones — a routine that skipped a pair
  // produces a log it will not open. That holds for steer too, whose dynamic pair helps fit the
  // kS it keeps even though the kV and kA beside it have nowhere to go on a position loop.
  //
  // Each settles its modules into the azimuth the ramp pushes along before handing over to the
  // upstream routine, whose own command keeps its upstream name — "sysid-quasistatic-forward-drive"
  // and its siblings — because the analyser's readers already know them.
  public Command driveQuasistatic(Direction direction) {
    return settledDriveRun(
        this::pointForward,
        driveCharacterisation.quasistatic(direction),
        "Drive.DriveQuasistatic[" + direction + "]");
  }

  public Command driveDynamic(Direction direction) {
    return settledDriveRun(
        this::pointForward,
        driveCharacterisation.dynamic(direction),
        "Drive.DriveDynamic[" + direction + "]");
  }

  public Command rotationQuasistatic(Direction direction) {
    return settledDriveRun(
        this::pointAroundTheSpin,
        rotationCharacterisation.quasistatic(direction),
        "Drive.RotationQuasistatic[" + direction + "]");
  }

  public Command rotationDynamic(Direction direction) {
    return settledDriveRun(
        this::pointAroundTheSpin,
        rotationCharacterisation.dynamic(direction),
        "Drive.RotationDynamic[" + direction + "]");
  }

  // No settle, and none to make: the module starts wherever it is parked, and where it is parked
  // is not a property the measurement depends on.
  public Command steerQuasistatic(Direction direction) {
    return steerRun(
        steerCharacterisation.quasistatic(direction), "Drive.SteerQuasistatic[" + direction + "]");
  }

  public Command steerDynamic(Direction direction) {
    return steerRun(
        steerCharacterisation.dynamic(direction), "Drive.SteerDynamic[" + direction + "]");
  }

  private Command settledDriveRun(Runnable point, Command routine, String name) {
    return instrumented(
        raised -> modules[DriveConstants.CHARACTERISED_MODULE].instrumentDrive(raised),
        coroutine -> {
          coroutine.await(settle(point));
          coroutine.await(routine);
        },
        name);
  }

  private Command steerRun(Command routine, String name) {
    return instrumented(
        raised -> modules[DriveConstants.CHARACTERISED_MODULE].instrumentSteer(raised),
        coroutine -> coroutine.await(routine),
        name);
  }

  // The applied-output frame is a 100 ms diagnostic and it is where the voltage column comes from,
  // so it runs at the loop rate for the length of a run and goes back afterwards. It goes up ahead
  // of the settle rather than ahead of the ramp: a frame requested at the ramp's first sample
  // arrives after it.
  private static Command instrumented(
      BooleanConsumer instrument, Consumer<Coroutine> body, String name) {
    return Command.noRequirements(
            coroutine -> {
              instrument.accept(true);
              body.accept(coroutine);
              instrument.accept(false);
            })
        // whenCanceled does not run when a body ends on its own and the line after the body does
        // not run when it is cancelled, so the frame is put back on both paths or on neither.
        .whenCanceled(() -> instrument.accept(false))
        .named(name);
  }

  // A ramp measures the drive motor, so the modules have to be pointing where it pushes before it
  // starts. From a module parked across the robot, the first fraction of a second of the ramp
  // would otherwise be logged while the wheel is being turned under itself.
  private Command settle(Runnable point) {
    return runRepeatedly(point)
        .named("Drive.Settle")
        .withTimeout(DriveConstants.CHARACTERISATION_SETTLE);
  }

  private void pointForward() {
    characteriseDrive(Volts.zero());
  }

  private void pointAroundTheSpin() {
    characteriseRotation(Volts.zero());
  }

  private void characteriseDrive(Voltage volts) {
    for (var module : modules) {
      module.characteriseDrive(Rotation2d.ZERO, volts);
    }
  }

  private void characteriseRotation(Voltage volts) {
    for (int i = 0; i < MODULES; i++) {
      modules[i].characteriseDrive(spinAzimuths[i], volts);
    }
  }

  // One module turns and the other three are dropped. Steer is a module-level measurement — the
  // module is what the gain is for — and four modules fighting the carpet at once is three extra
  // ways for the one being measured to be pushed.
  private void characteriseSteer(Voltage volts) {
    for (int i = 0; i < MODULES; i++) {
      if (i == DriveConstants.CHARACTERISED_MODULE) {
        modules[i].characteriseSteer(volts);
      } else {
        modules[i].stop();
      }
    }
  }

  private void logDriveRamp(SysIdRoutineLog log) {
    var module = modules[DriveConstants.CHARACTERISED_MODULE];
    log.motor(module.getName())
        .voltage(module.getDriveAppliedVoltage())
        .linearPosition(module.getDriveDistance())
        .linearVelocity(module.getDriveSpeed());
  }

  private void logSteerRamp(SysIdRoutineLog log) {
    var module = modules[DriveConstants.CHARACTERISED_MODULE];
    log.motor(module.getName())
        .voltage(module.getSteerAppliedVoltage())
        .angularPosition(module.getSteerRotation())
        .angularVelocity(module.getSteerRate());
  }

  // The robot's rotation, not a wheel's. What the fit is for is turning the robot to an angle: kS
  // is the smallest omega command that breaks the robot away at all, and kV and kA give the
  // largest a profile may ask for — none of which a module-level test can produce. The Pigeon's
  // yaw accumulates past a turn, so the position column is continuous where a Rotation2d wraps.
  private void logRotationRamp(SysIdRoutineLog log) {
    var module = modules[DriveConstants.CHARACTERISED_MODULE];
    log.motor(module.getName())
        .voltage(module.getDriveAppliedVoltage())
        .angularPosition(gyroYaw())
        .angularVelocity(gyroYawRate());
  }

  // Forward is counter-clockwise, the sign every omega in this project carries.
  public Command measureWheelRadius(Direction direction) {
    return run(coroutine -> {
          var omega =
              new SlewRateLimiter(DriveConstants.WHEEL_RADIUS_RAMP.in(RadiansPerSecondPerSecond));
          double target =
              DriveConstants.WHEEL_RADIUS_OMEGA.in(RadiansPerSecond)
                  * (direction == Direction.FORWARD ? 1 : -1);
          // A radius left over from the previous run is indistinguishable from this one's until
          // this one has turned far enough to have an answer.
          characterisationLog.log("WheelRadiusComplete", false);

          // Spun up before anything is counted. The modules slew to the spin azimuths while the
          // wheels are already being driven, and roll measured against yaw the robot has not
          // turned yet biases the radius small.
          var settling = Timer.createStarted();
          while (!settling.hasElapsed(DriveConstants.CHARACTERISATION_SETTLE)) {
            setVelocities(new ChassisVelocities(0, 0, omega.calculate(target)));
            coroutine.yield();
          }

          var startYaw = gyroYaw();
          var startTravel = wheelTravel();

          while (true) {
            setVelocities(new ChassisVelocities(0, 0, omega.calculate(target)));

            var turned = gyroYaw().minus(startYaw);
            double rolled = averageRoll(startTravel);
            characterisationLog.log("WheelRadiusYaw", turned);
            characterisationLog.log("WheelRadiusRoll", Radians.of(rolled));
            characterisationLog.log(
                "EffectiveWheelRadius",
                Meters.of(effectiveWheelRadius(turned.in(Radians), rolled)));
            characterisationLog.log(
                "WheelRadiusComplete",
                Math.abs(turned.in(Radians))
                    >= DriveConstants.WHEEL_RADIUS_MIN_ROTATION.in(Radians));
            coroutine.yield();
          }
        })
        .whenCanceled(this::stopModules)
        .named("Drive.MeasureWheelRadius[" + direction + "]");
  }

  // Each wheel rolled through an arc, and the robot turned through an arc at the drive radius. The
  // two are the same arc, so the radius that makes them agree is the one the wheels have. It is
  // deliberately not WHEEL_RADIUS: the encoder's own metres already carry the assumed radius, so
  // dividing it back out is what leaves a measurement rather than a restatement.
  static double effectiveWheelRadius(double turnedRadians, double rolledRadians) {
    if (rolledRadians <= 0) {
      return Double.NaN;
    }
    return Math.abs(turnedRadians) * DriveConstants.DRIVE_RADIUS.in(Meters) / rolledRadians;
  }

  private double[] wheelTravel() {
    var travel = new double[MODULES];
    for (int i = 0; i < MODULES; i++) {
      travel[i] = modules[i].getDriveDistance().in(Meters) / DriveConstants.WHEEL_RADIUS.in(Meters);
    }
    return travel;
  }

  // Absolute, per module, because a module that ran backwards rolled just as far. Averaged over
  // four, because one module's slip is a quarter of the error rather than all of it.
  private double averageRoll(double[] from) {
    var now = wheelTravel();
    double total = 0;
    for (int i = 0; i < MODULES; i++) {
      total += Math.abs(now[i] - from[i]);
    }
    return total / MODULES;
  }

  // The winner of a bench session, applied to every module of that role. Nothing here persists it,
  // so it lasts until the next power cycle and no longer.
  public void applyGains(ModuleGains newGains) {
    gains = newGains;
    for (var module : modules) {
      module.applyGains(newGains);
    }
    if (physics != null) {
      buildLoops(newGains);
    }
  }

  // What the controllers hold now, not what was compiled in: a tuning opmode rebuilt by a disable
  // seeded from the constants would show the deployed gain beside a controller holding a tuned one.
  public ModuleGains getGains() {
    return gains;
  }

  // Open loop, unlike everything else that drives: a velocity loop answers a shove by spinning the
  // wheel back to its setpoint, and a driver reads that as the robot arguing. A voltage does what
  // the stick did.
  public Command driverControl(CommandGamepad driver, Supplier<Rotation2d> driverHeading) {
    // Read every loop: the alliance arrives after the Driver Station does, and latching it at
    // construction hands a red driver blue controls for the whole match.
    return run(coroutine -> {
          // A local, so a cancel clears it and an auto's heading is never carried into teleop.
          var hold = new HeadingHold();
          while (true) {
            driveHoldingHeading(
                hold, driverVelocities(driver, FieldConstants.onRed()), driverHeading.get());
            coroutine.yield();
          }
        })
        .whenCanceled(
            () -> {
              stopModules();
              headingHoldLog.log("Active", false);
              headingHoldLog.log("Omega", RadiansPerSecond.zero());
            })
        .named("Drive.DriverControl");
  }

  // One loop of driverControl, open to a test that has no gamepad to hand it.
  void driveHoldingHeading(
      HeadingHold hold, ChassisVelocities fieldVelocities, Rotation2d driverHeading) {
    var yaw = getGyroOrientation().toRotation2d();
    var velocities =
        teleopVelocities(
            hold,
            fieldVelocities,
            yaw,
            gyroYawRate().in(RadiansPerSecond),
            driverHeading,
            Timer.getTimestamp());
    setOpenLoopVelocities(velocities);

    var target = hold.isActive() ? Rotation2d.fromRadians(hold.target()) : yaw;
    headingHoldLog.log("Active", hold.isActive());
    headingHoldLog.log("Target", target, Rotation2d.struct);
    headingHoldLog.log("DriverTarget", target.plus(driverHeading.minus(yaw)), Rotation2d.struct);
    headingHoldLog.log("Error", target.minus(yaw).getMeasure());
    headingHoldLog.log(
        "Omega",
        RadiansPerSecond.of(hold.isActive() ? velocities.omega - fieldVelocities.omega : 0));
  }

  // Robot-relative. The hold's omega joins the driver's before the wheels are desaturated, so a
  // full translation leaves it a share rather than none.
  static ChassisVelocities teleopVelocities(
      HeadingHold hold,
      ChassisVelocities fieldVelocities,
      Rotation2d gyroYaw,
      double yawRateRadPerSec,
      Rotation2d driverHeading,
      double nowSeconds) {
    double omega =
        hold.update(
            gyroYaw.getRadians(),
            yawRateRadPerSec,
            fieldVelocities.vx != 0 || fieldVelocities.vy != 0,
            fieldVelocities.omega != 0,
            nowSeconds);
    return new ChassisVelocities(
            fieldVelocities.vx, fieldVelocities.vy, fieldVelocities.omega + omega)
        .toRobotRelative(driverHeading);
  }

  private NeedsNameBuilderStage robotRelative(
      Supplier<ChassisVelocities> velocities, Consumer<ChassisVelocities> output) {
    return run(coroutine -> {
          while (true) {
            output.accept(velocities.get());
            coroutine.yield();
          }
        })
        .whenCanceled(this::stopModules);
  }

  private static ChassisVelocities driverVelocities(CommandGamepad driver, boolean onRed) {
    return driverVelocities(driver.getLeftY(), driver.getLeftX(), driver.getRightX(), onRed);
  }

  // Away from the driver station is +x and to the driver's left is +y, and both stick axes read
  // the other way round.
  //
  // WPILib's field frame puts +x at the blue wall whichever alliance is driving, so a blue
  // driver's forward is -x and a red driver's is +x. The axes and the alliance arrive as doubles
  // because a
  // CommandGamepad needs the HAL and DriverStationSim.setAllianceStationId segfaults the test
  // JVM: what cannot be reached from Tier 1 is what nobody checks.
  static ChassisVelocities driverVelocities(
      double leftY, double leftX, double rightX, boolean onRed) {
    double perspective = onRed ? 1 : -1;
    return new ChassisVelocities(
        DriveConstants.MAX_VELOCITY.times(stick(-leftY) * perspective),
        DriveConstants.MAX_VELOCITY.times(stick(-leftX) * perspective),
        // A rotation about field centre does not change which way is clockwise, so the spin is
        // the one component the perspective leaves alone.
        DriveConstants.DRIVER_MAX_ANGULAR_VELOCITY.times(stick(-rightX)));
  }

  // Asymptotically linear: the curve eases out of zero over the width and then converges onto the
  // straight line, so there is one line for muscle memory to learn rather than a flat zone whose
  // edge the driver has to find. The hard zero is narrower than the easing and lands where the
  // curve is already worth about a fifth of a percent, so it is a step nobody can feel.
  static double stick(double axis) {
    if (Math.abs(axis) < DriveConstants.DRIVER_DEADBAND) {
      return 0;
    }
    double width = DriveConstants.DRIVER_CURVE_WIDTH;
    return (axis - width * Math.tanh(axis / width)) / (1 - width * Math.tanh(1 / width));
  }

  public void setVelocities(ChassisVelocities velocities) {
    var states = moduleTargets(velocities);
    for (int i = 0; i < MODULES; i++) {
      modules[i].setTarget(states[i]);
    }
  }

  public void setOpenLoopVelocities(ChassisVelocities velocities) {
    var states = moduleTargets(velocities);
    for (int i = 0; i < MODULES; i++) {
      modules[i].setOpenLoopTarget(states[i]);
    }
  }

  private SwerveModuleVelocity[] moduleTargets(ChassisVelocities velocities) {
    var target = velocities.discretize(Constants.LOOP_PERIOD.in(Seconds));
    var states =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(target),
            DriveConstants.MAX_VELOCITY.in(MetersPerSecond));
    // What the wheels were actually asked for, which is what the measurement can be subtracted
    // from. A translation and a spin at once oversaturate the modules, and the caller's request
    // then names a chassis velocity nothing ever attempted.
    desiredVelocities = kinematics.toChassisVelocities(states);
    return states;
  }

  public void stopModules() {
    for (var module : modules) {
      module.stop();
    }
    desiredVelocities = new ChassisVelocities();
  }

  // followPath returns normally on a timeout rather than throwing, so a routine that awaited it
  // cannot otherwise tell a path that finished from one that gave up a metre short.
  public boolean lastPathTimedOut() {
    return pathTimedOut;
  }

  public boolean lastDriveToPoseTimedOut() {
    return driveToPoseTimedOut;
  }

  public Rotation3d getGyroOrientation() {
    if (physics != null) {
      return new Rotation3d(simGyro.roll(), simGyro.pitch(), simGyro.yaw());
    }
    // Not Pigeon2.getRotation3d(): through 26.50.0-alpha-1 nothing drives the four quaternion
    // signals it reads in simulation, so it answers identity there for ever. Yaw, pitch and roll
    // are driven, and are the same three numbers.
    return new Rotation3d(
        gyro.getRoll().getValue(), gyro.getPitch().getValue(), gyro.getYaw().getValue());
  }

  private Angle gyroYaw() {
    return physics != null ? simGyro.yaw() : gyro.getYaw().getValue();
  }

  private AngularVelocity gyroYawRate() {
    return physics != null ? simGyro.yawRate() : gyro.getAngularVelocityZWorld().getValue();
  }

  // The steer encoders carry the azimuth and the absolute sensors carry the truth, so the two are
  // reconciled on the robot's clock rather than only at construction.
  public void updateSteerSeeds() {
    for (var module : modules) {
      module.updateSteerSeed();
    }
  }

  public void updateYawRateHistory() {
    yawRateHistory.addSample(
        // The monotonic clock, because a vision timestamp and the estimator's own buffer are both
        // on it. Keyed on Timer.getTimestamp() instead, every query answers empty the moment
        // something replaces the time base, and a fail-closed gate rejects every frame in silence.
        Timer.getMonotonicTimestamp(),
        // The buffer holds rad/s; the Pigeon signal reports deg/s.
        gyroYawRate().in(RadiansPerSecond));
  }

  public Optional<AngularVelocity> maxAbsYawRate(double startTime, double endTime) {
    return maxAbsYawRate(yawRateHistory, startTime, endTime);
  }

  // Empty is not zero: it means no history covers the window. Unlike PoseEstimator3d.sampleAt this
  // does not clamp to the nearest sample, because a gate that fails open is not a gate.
  static Optional<AngularVelocity> maxAbsYawRate(
      TimeInterpolatableBuffer<Double> history, double startTime, double endTime) {
    var max =
        history.getInternalBuffer().subMap(startTime, true, endTime, true).values().stream()
            .mapToDouble(Math::abs)
            .max();

    return max.isPresent() ? Optional.of(RadiansPerSecond.of(max.getAsDouble())) : Optional.empty();
  }

  public SwerveModulePosition[] getModulePositions() {
    var positions = new SwerveModulePosition[MODULES];
    for (int i = 0; i < MODULES; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  public SwerveDriveKinematics getKinematics() {
    return kinematics;
  }

  public ChassisVelocities getMeasuredVelocities() {
    return kinematics.toChassisVelocities(measuredStates());
  }

  public void log() {
    logStartAlignment();
    var measured = measuredStates();
    chassisLog.log("DesiredVelocities", desiredVelocities, ChassisVelocities.struct);
    chassisLog.log(
        "MeasuredVelocities", kinematics.toChassisVelocities(measured), ChassisVelocities.struct);
    // The array form is what the visualiser consumes and the named subtables are what a human
    // reads, and a corner/index mismatch is only visible if both are written.
    moduleLog.log("DesiredStates", desiredStates(), SwerveModuleVelocity.struct);
    moduleLog.log("MeasuredStates", measured, SwerveModuleVelocity.struct);
    odometryLog.log("GyroHeading", getGyroOrientation(), Rotation3d.struct);
    // The buffer's own newest sample rather than a second read of the signal: a GyroRate that
    // stayed healthy while nothing was sampling would hide a blind gate rather than show it.
    var latestYawRate = yawRateHistory.getInternalBuffer().lastEntry();
    if (latestYawRate != null) {
      odometryLog.log("GyroRate", RadiansPerSecond.of(latestYawRate.getValue()));
    }
    for (var module : modules) {
      module.log();
    }
  }

  // Empty on a robot, which has no true pose to give.
  public Optional<Pose3d> truePose() {
    return Optional.ofNullable(physics).map(SwerveDriveSim::truePose);
  }

  // Empty on a robot, which has no sim world to look through.
  public Optional<TagSighting> sightTags(CameraView camera, List<FieldTag> tags) {
    return Optional.ofNullable(physics).map(p -> p.sightTags(camera, tags));
  }

  // Does nothing on a robot, which a person carries.
  public void placeInSim(Pose2d pose) {
    if (physics == null) {
      return;
    }
    physics.resetPose(pose);
    // Being carried is not rotation the gyro should report.
    lastTrueRotation = pose.getRotation();
  }

  // Does nothing on a robot. A field-frame force at a robot-relative point, as something hitting
  // it.
  public void shoveInSim(double fxNewtons, double fyNewtons, Translation2d at, Time duration) {
    if (physics != null) {
      physics.applyExternalForce(fxNewtons, fyNewtons, at.getX(), at.getY(), duration.in(Seconds));
    }
  }

  public void simulationStart() {
    simYaw = Radians.zero();
    simGyro = GyroSample.ZERO;
    lastTrueRotation = physics.truePose().toPose2d().getRotation();
    // setYaw's offset is integrated on top of whatever setRawYaw writes, by design, so zeroing
    // one leaves the other's offset in every reading with nothing in the log to show it.
    retry(() -> gyroSim.setRawYaw(0));
    retry(() -> gyro.setYaw(0));
  }

  public void updateSim() {
    // Before the step, which moves the plant a loop ahead of the clock that stamps the log.
    simLog.log("TruePose", physics.truePose(), Pose3d.struct);

    retry(() -> gyroSim.setSupplyVoltage(physics.batteryVoltage()));

    var driveVolts = new double[MODULES];
    var steerVolts = new double[MODULES];
    // A slip can start and end inside one period, so it is ORed over the sub-steps.
    var slipped = new boolean[MODULES];
    var state = physics.moduleStates();
    for (int i = 0; i < MODULES; i++) {
      driveLoops[i].setSetpoint(modules[i].getDriveSetpoint());
      steerLoops[i].setSetpoint(modules[i].getSteerSetpoint());
    }

    // The setpoints are held constant across the sub-steps, which is what reproduces a 200 Hz
    // robot commanding a 1 kHz controller rather than pretending they run at the same rate.
    for (int step = 0; step < SUB_STEPS; step++) {
      double rail = physics.batteryVoltage().in(Volts);
      for (int i = 0; i < MODULES; i++) {
        // In the units the device closes in: the drive encoder's RPM and the steer encoder's
        // motor rotations, which is what makes the native gains above the right ones to use.
        double driveRpm =
            state[i].wheelVelocityRadPerSec()
                * DriveConstants.WHEEL_RADIUS.in(Meters)
                / DriveConstants.DRIVE_VELOCITY_FACTOR;
        double steerMotorRotations =
            DriveConstants.steerMotorRotations(state[i].azimuthRotations());
        if (!modules[i].isClosingLoops()) {
          // Zero volts into the plant is a shorted motor, which is what idleMode kBrake makes a
          // stopped SPARK. Coasting would have to zero the current instead.
          driveVolts[i] = 0;
          steerVolts[i] = 0;
        } else {
          // An axis written a voltage — open-loop teleop, or a characterisation ramp — has no
          // loop here to model: the number the SPARK was handed is the number the plant gets.
          driveVolts[i] =
              modules[i].isDriveVoltageMode()
                  ? modules[i].getDriveVolts()
                  : driveLoops[i].calculate(driveRpm, SUB_STEP, rail)
                      + modules[i].getDriveArbFeedforwardVolts();
          steerVolts[i] =
              modules[i].isSteerVoltageMode()
                  ? modules[i].getSteerVolts()
                  : steerLoops[i].calculate(steerMotorRotations, SUB_STEP, rail);
        }
      }
      state = physics.update(driveVolts, steerVolts, SUB_STEP);
      for (int i = 0; i < MODULES; i++) {
        slipped[i] |= state[i].slipping();
      }
    }

    double busVolts = physics.batteryVoltage().in(Volts);
    // The rail the plant clamped against, not the one it sagged to afterwards: the SPARK reports
    // a duty cycle and a bus voltage measured together, and dividing by the later number puts the
    // duty outside [-1, 1].
    double appliedRail = physics.appliedRailVoltage().in(Volts);
    for (int i = 0; i < MODULES; i++) {
      // Native units, since alpha-7 removed the conversion factors the device used to apply:
      // motor rotations and RPM for the encoders, volts for the analog. Each is written as the
      // mechanism's own conversion inverted, so the two cannot drift apart.
      driveEncoderSims[i].setPosition(
          state[i].wheelPositionRad()
              * DriveConstants.WHEEL_RADIUS.in(Meters)
              / DriveConstants.DRIVE_POSITION_FACTOR);
      driveEncoderSims[i].setVelocity(
          state[i].wheelVelocityRadPerSec()
              * DriveConstants.WHEEL_RADIUS.in(Meters)
              / DriveConstants.DRIVE_VELOCITY_FACTOR);
      steerEncoderSims[i].setPosition(
          DriveConstants.steerMotorRotations(state[i].azimuthRotations()));
      steerEncoderSims[i].setVelocity(
          state[i].azimuthRadPerSec() / (2 * Math.PI) / DriveConstants.STEER_MOTOR_VELOCITY_FACTOR);
      steerSensorSims[i].setPosition(
          modules[i].toSensorRotations(state[i].azimuth())
              / DriveConstants.STEER_SENSOR_POSITION_FACTOR);
      // The plant's applied volts, not the mechanism's commanded ones: the model clamps where the
      // controller does, and this is the signal that reports the clamp.
      driveOutputSims[i].set(state[i].driveAppliedVolts(), appliedRail);
      steerOutputSims[i].set(state[i].steerAppliedVolts(), appliedRail);
    }

    SystemcoreSim.setVInVoltage(busVolts);

    // The Pigeon integrates what setRawYaw is handed, so it has to be a continuous angle. A
    // Rotation2d is wrapped, and handing it one steps a whole turn at the boundary, which the
    // emulated yaw then takes as real rotation the robot never did.
    var trueRotation = physics.truePose().toPose2d().getRotation();
    simYaw = simYaw.plus(trueRotation.minus(lastTrueRotation).getMeasure());
    lastTrueRotation = trueRotation;
    simDrift = simDrift.plus(DriveConstants.GYRO_SIM_DRIFT.times(Constants.LOOP_PERIOD));
    var yaw = simYaw.plus(simDrift);
    var yawRate = RadiansPerSecond.of(physics.trueVelocity().omega);
    // WPILib's sign, nose-up negative; the Pigeon's own is unchecked.
    var attitude = physics.trueAttitude();
    simGyro =
        new GyroSample(
            Radians.of(Math.round(yaw.in(Radians) / PIGEON_YAW_LSB) * PIGEON_YAW_LSB),
            attitude.getMeasureY(),
            attitude.getMeasureX(),
            yawRate);
    // Still written, for anything outside this class that looks at the device.
    retry(() -> gyroSim.setRawYaw(yaw));
    retry(() -> gyroSim.setAngularVelocityZ(yawRate));
    retry(() -> gyroSim.setPitch(attitude.getMeasureY()));
    retry(() -> gyroSim.setRoll(attitude.getMeasureX()));

    simLog.log("WheelLoads", physics.wheelLoads());
    simLog.log("ChassisContact", physics.chassisTouchesField());
    simLog.log("ModuleSlip", slipped);
  }

  private SwerveModuleVelocity[] desiredStates() {
    var states = new SwerveModuleVelocity[MODULES];
    for (int i = 0; i < MODULES; i++) {
      states[i] = modules[i].getDesiredVelocity();
    }
    return states;
  }

  private SwerveModuleVelocity[] measuredStates() {
    var states = new SwerveModuleVelocity[MODULES];
    for (int i = 0; i < MODULES; i++) {
      states[i] = modules[i].getMeasuredVelocity();
    }
    return states;
  }

  // A simulation write is not a config write, so it never raises an alert: constructing one every
  // loop under a fixed id throws on the duplicate.
  private static void retry(Supplier<StatusCode> write) {
    for (int attempt = 1; attempt <= PHOENIX_ATTEMPTS; attempt++) {
      if (write.get().isOK()) {
        return;
      }
    }
  }
}
