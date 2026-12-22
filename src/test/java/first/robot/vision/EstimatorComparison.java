// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Seconds;

import first.robot.Constants;
import first.robot.DriveConstants;
import first.robot.mechanisms.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.wpilib.command3.Scheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// Drives the simulated robot once per script and seed with every condition riding along, so they
// all see the same motion and the same base camera noise. The script steers by the true pose, so
// no estimate can change what the robot does.
final class EstimatorComparison {
  static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  // PhotonLocalizer's own optimize period.
  static final double STEP = 0.02;
  private static final int LOOPS_PER_STEP = (int) Math.round(STEP / LOOP);
  private static final double SETTLE = 1.0;
  private static final double POSITION_GAIN = 3.0;
  private static final double HEADING_GAIN = 4.0;
  private static final double MAX_SPEED = 3.5;

  interface Script {
    double seconds();

    Pose2d target(double t);

    // Robot-relative, in place of following the target.
    default Optional<ChassisVelocities> override(double t) {
      return Optional.empty();
    }

    default void disturb(double t, Drive drive) {}
  }

  // One sample per step, times from the script's start.
  record Run(List<Double> times, List<Pose3d> truth, List<EstimatorTrial> trials) {}

  private record BaseCamera(Camera mount, PhotonCamera frames) {}

  private final TelemetryTable log;
  private final Drive drive;
  private final Field layout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  private int runs;

  EstimatorComparison(TelemetryTable log) {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    this.log = log;
    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            Scheduler.createIndependentScheduler());
    drive.simulationStart();
  }

  Field layout() {
    return layout;
  }

  Run run(
      Script script,
      List<Camera> mounts,
      List<EstimatorTrial.Condition> conditions,
      long seed,
      String name) {
    return run(script, mounts, conditions, MovedField.still(), seed, name);
  }

  Run run(
      Script script,
      List<Camera> mounts,
      List<EstimatorTrial.Condition> conditions,
      MovedField field,
      long seed,
      String name) {
    var runLog = log.getTable(name);
    var prefix = "run" + runs++ + "-";
    var start = script.target(0);
    drive.placeInSim(start);
    var world = new VisionSim(layout, drive::sightTags, seed, runLog.getTable("BaseCameras"));
    var cameras = new ArrayList<BaseCamera>();
    for (var mount : mounts) {
      var base = new Camera(prefix + mount.name(), mount.robotToCamera());
      var photonCamera = new PhotonCamera(base.name());
      world.add(base, photonCamera);
      cameras.add(new BaseCamera(base, photonCamera));
    }
    var bases = cameras.stream().map(BaseCamera::mount).toList();
    var trials = new ArrayList<EstimatorTrial>();
    for (var condition : conditions) {
      trials.add(
          new EstimatorTrial(
              condition,
              bases,
              drive,
              new Pose3d(start),
              layout,
              seed,
              runLog.getTable(condition.name())));
    }

    var run = new Run(new ArrayList<>(), new ArrayList<>(), trials);
    int settle = (int) Math.round(SETTLE / LOOP);
    int loops = (int) Math.round(script.seconds() / LOOP);
    for (int i = -settle; i < loops; i++) {
      double t = i * LOOP;
      long nanos = RobotController.getMonotonicTime();
      drive.updateSteerSeeds();
      drive.updateYawRateHistory();
      var truth = drive.truePose().orElseThrow();
      if (i <= 0) {
        trials.forEach(trial -> trial.settle(drive));
      }
      if (i == 0) {
        trials.forEach(trial -> trial.reset(truth, nanos));
      } else if (i > 0) {
        trials.forEach(trial -> trial.periodic(drive, nanos));
        if (i % LOOPS_PER_STEP == 0) {
          run.times().add(t);
          run.truth().add(truth);
          runLog.log("TruePose", truth, Pose3d.struct);
          trials.forEach(EstimatorTrial::step);
        }
      }

      drive.setVelocities(
          script
              .override(Math.max(t, 0))
              .filter(v -> t >= 0)
              .orElseGet(() -> follow(script, Math.max(t, 0), t >= 0, truth.toPose2d())));
      if (i >= 0) {
        script.disturb(t, drive);
      }
      drive.updateSim();
      // Before the cameras look: VisionSim stamps the pose it is given with the clock, and the
      // plant
      // has already moved on by a loop.
      SimHooks.stepTiming(LOOP);
      field.apply(t, layout, world);
      world.update(drive.truePose().orElseThrow());
      for (var camera : cameras) {
        for (var frame : camera.frames().getAllUnreadResults()) {
          if (i < 0) {
            continue;
          }
          var actual = FrameFaults.Calibration.of(camera.frames()).orElseThrow();
          double arrival = t + LOOP;
          trials.forEach(trial -> trial.capture(arrival, camera.mount().name(), frame, actual));
        }
      }
    }
    drive.stopModules();
    trials.forEach(EstimatorTrial::close);
    world.close();
    cameras.forEach(camera -> camera.frames().close());
    return run;
  }

  static ChassisVelocities follow(Script script, double t, boolean moving, Pose2d truth) {
    var target = script.target(t);
    double vx = POSITION_GAIN * (target.getX() - truth.getX());
    double vy = POSITION_GAIN * (target.getY() - truth.getY());
    double omega = HEADING_GAIN * target.getRotation().minus(truth.getRotation()).getRadians();
    if (moving) {
      var next = script.target(t + LOOP);
      vx += (next.getX() - target.getX()) / LOOP;
      vy += (next.getY() - target.getY()) / LOOP;
      omega += next.getRotation().minus(target.getRotation()).getRadians() / LOOP;
    }
    double speed = Math.hypot(vx, vy);
    double limit = speed > MAX_SPEED ? MAX_SPEED / speed : 1;
    var robotRelative =
        new Translation2d(vx * limit, vy * limit).rotateBy(truth.getRotation().unaryMinus());
    return new ChassisVelocities(robotRelative.getX(), robotRelative.getY(), omega);
  }

  static ErrorSummary translationErrors(List<Pose3d> estimates, List<Pose3d> truth) {
    var errors = new double[truth.size()];
    for (int i = 0; i < errors.length; i++) {
      errors[i] = ErrorSummary.translationError(estimates.get(i), truth.get(i));
    }
    return ErrorSummary.of(errors);
  }

  // Degrees.
  static ErrorSummary headingErrors(List<Pose3d> estimates, List<Pose3d> truth) {
    var errors = new double[truth.size()];
    for (int i = 0; i < errors.length; i++) {
      errors[i] = headingError(estimates.get(i), truth.get(i));
    }
    return ErrorSummary.of(errors);
  }

  static double headingError(Pose3d estimate, Pose3d truth) {
    Rotation2d heading = estimate.toPose2d().getRotation();
    return Math.abs(heading.minus(truth.toPose2d().getRotation()).getDegrees());
  }

  record Recovery(double peakMetres, double seconds) {}

  // From the end of a hit until the error stays under the limit for `held` seconds. Infinite if
  // it has not by `until`, when the next one starts.
  static Recovery recovery(
      Run run, List<Pose3d> estimates, double hitStart, double hitEnd, double until, double limit) {
    double held = 0.25;
    double peak = 0;
    double under = Double.NaN;
    double recovered = Double.POSITIVE_INFINITY;
    for (int i = 0; i < run.times().size(); i++) {
      double t = run.times().get(i);
      if (t < hitStart || t >= until) {
        continue;
      }
      double error = ErrorSummary.translationError(estimates.get(i), run.truth().get(i));
      peak = Math.max(peak, error);
      if (t < hitEnd) {
        continue;
      }
      if (error > limit) {
        under = Double.NaN;
      } else if (Double.isNaN(under)) {
        under = t;
      }
      if (!Double.isNaN(under) && t - under >= held && Double.isInfinite(recovered)) {
        recovered = under - hitEnd;
      }
    }
    return new Recovery(peak, recovered);
  }
}
