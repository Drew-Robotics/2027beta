// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

public final class HolonomicPathFollower implements PathFollower {
  public record Config(
      double xKp,
      double yKp,
      double thetaKp,
      Distance positionTolerance,
      Angle headingTolerance,
      Time timeoutMargin,
      Pause pause) {
    public Config withPause(Pause pause) {
      return new Config(
          xKp, yKp, thetaKp, positionTolerance, headingTolerance, timeoutMargin, pause);
    }
  }

  // The path clock stops once the tracking error has stayed above `above` for `after`, and starts
  // again as soon as it is under `resumeBelow`. A pause that adds up to `cap` ends the path.
  public record Pause(Distance above, Time after, Distance resumeBelow, Time cap) {
    public static final Pause NEVER =
        new Pause(
            Meters.of(Double.POSITIVE_INFINITY),
            Seconds.of(0),
            Meters.of(Double.POSITIVE_INFINITY),
            Seconds.of(Double.POSITIVE_INFINITY));
  }

  private static final Translation2d NO_FORCE = Translation2d.ZERO;

  private final HolonomicTrajectory trajectory;
  private final WheelForces forces;
  private final Supplier<Pose2d> pose;
  private final DoubleSupplier clockSeconds;
  private final Config config;
  private final TelemetryTable followingLog;
  private final double startSeconds;

  private HolonomicSample setpoint;
  private boolean paused;
  private double pausedSince;
  private double pausedBefore;
  private double aboveSince = Double.NaN;

  public HolonomicPathFollower(
      PlannedPath path,
      Supplier<Pose2d> pose,
      DoubleSupplier clockSeconds,
      Config config,
      TelemetryTable followingLog) {
    this.trajectory = path.trajectory();
    this.forces = path.forces();
    this.pose = pose;
    this.clockSeconds = clockSeconds;
    this.config = config;
    this.followingLog = followingLog;
    startSeconds = clockSeconds.getAsDouble();
    setpoint = trajectory.start();
  }

  private double pausedSeconds(double now) {
    return pausedBefore + (paused ? now - pausedSince : 0);
  }

  // Wall time since the start less the time spent paused.
  private double pathSeconds(double now) {
    return now - startSeconds - pausedSeconds(now);
  }

  @Override
  public ChassisVelocities nextFieldRelativeVelocities() {
    double now = clockSeconds.getAsDouble();
    var current = pose.get();
    if (!paused) {
      setpoint = trajectory.sampleAt(pathSeconds(now));
    }
    var error = setpoint.pose.getTranslation().minus(current.getTranslation());
    var headingError = setpoint.pose.getRotation().minus(current.getRotation());
    updatePause(now, error.getNorm());
    log(now, error, headingError);

    var correction =
        new ChassisVelocities(
            config.xKp() * error.getX(),
            config.yKp() * error.getY(),
            config.thetaKp() * headingError.getRadians());
    if (paused) {
      return clampTranslation(correction);
    }
    return correction.plus(setpoint.velocity);
  }

  private void updatePause(double now, double trackingError) {
    var pause = config.pause();
    if (paused) {
      if (trackingError < pause.resumeBelow().in(Meters)) {
        pausedBefore += now - pausedSince;
        paused = false;
      }
      return;
    }
    if (trackingError <= pause.above().in(Meters)) {
      aboveSince = Double.NaN;
      return;
    }
    if (Double.isNaN(aboveSince)) {
      aboveSince = now;
    }
    if (now - aboveSince >= pause.after().in(Seconds)) {
      paused = true;
      pausedSince = now;
      aboveSince = Double.NaN;
    }
  }

  private static ChassisVelocities clampTranslation(ChassisVelocities velocities) {
    double speed = Math.hypot(velocities.vx, velocities.vy);
    double limit = DriveConstants.MAX_VELOCITY.in(MetersPerSecond);
    if (speed <= limit) {
      return velocities;
    }
    double scale = limit / speed;
    return new ChassisVelocities(velocities.vx * scale, velocities.vy * scale, velocities.omega);
  }

  public boolean isPaused() {
    return paused;
  }

  // Read after nextFieldRelativeVelocities() in the same iteration. The planned acceleration and
  // wheel forces describe a manoeuvre a paused robot is not making, so a pause hands on neither.
  public ChassisAccelerations currentAcceleration() {
    return paused ? new ChassisAccelerations() : setpoint.acceleration;
  }

  // Read after nextFieldRelativeVelocities() in the same iteration.
  public Translation2d currentWheelForce(int module) {
    return paused ? NO_FORCE : forces.at(setpoint.time, module);
  }

  // Read after nextFieldRelativeVelocities() in the same iteration.
  public double setpointSeconds() {
    return setpoint.time;
  }

  // Not time alone: a robot pinned against a defender runs the clock out where it is standing, and
  // a follower that reports done there hands the next command a robot a metre from where it thinks.
  @Override
  public boolean isFinished() {
    return reachedEnd() || timedOut();
  }

  // Past the path's duration plus the margin in path time, or paused for longer than the cap. The
  // cap does not restart the clock: a path resumed from where it was pinned cuts the corner.
  public boolean timedOut() {
    double now = clockSeconds.getAsDouble();
    return !reachedEnd()
        && (pathSeconds(now) >= trajectory.duration() + config.timeoutMargin().in(Seconds)
            || pausedSeconds(now) >= config.pause().cap().in(Seconds));
  }

  private boolean reachedEnd() {
    var current = pose.get();
    var end = trajectory.end().pose;
    return pathSeconds(clockSeconds.getAsDouble()) >= trajectory.duration()
        && end.getTranslation().getDistance(current.getTranslation())
            <= config.positionTolerance().in(Meters)
        && Math.abs(end.getRotation().minus(current.getRotation()).getRadians())
            <= config.headingTolerance().in(Radians);
  }

  public Pose2d[] plannedPath() {
    return trajectory.getSamples().stream().map(sample -> sample.pose).toArray(Pose2d[]::new);
  }

  private void log(double now, Translation2d error, Rotation2d headingError) {
    // Rotated into the sample's heading frame, because raw x and y cannot tell "on the path and
    // running late" from "on time and a metre left", and those have different causes.
    var track = error.rotateBy(setpoint.pose.getRotation().unaryMinus());
    followingLog.log("Setpoint", setpoint, HolonomicSample.struct);
    followingLog.log("AlongTrackError", Meters.of(track.getX()));
    followingLog.log("CrossTrackError", Meters.of(track.getY()));
    followingLog.log("HeadingError", headingError.getMeasure());
    followingLog.log("TrackingError", Meters.of(error.getNorm()));
    followingLog.log("Paused", paused);
    followingLog.log("PathSeconds", Seconds.of(pathSeconds(now)));
    followingLog.log("PausedSeconds", Seconds.of(pausedSeconds(now)));
  }
}
