// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.function.DoubleSupplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

// Two profiles, one on the distance to the target and one on the heading error, each seeded from
// the measured velocity and each tracking its own setpoint, so a vision correction moves the error
// the feedback sees and not the plan. Everything in and out is field-relative.
public final class DriveToPoseController {
  public record Config(
      Translation translation, Heading heading, Time settleTime, Time timeoutMargin) {}

  // Each axis's feedforward fades from nothing at feedforwardMin to all of it at feedforwardMax,
  // so the last centimetres and the last degrees are feedback alone. An error resetError from the
  // profile's own setpoint is not a correction but a different robot, and the profile starts again
  // from the measurement.
  public record Translation(
      double kP,
      LinearVelocity maxVelocity,
      LinearAcceleration maxAcceleration,
      Distance feedforwardMin,
      Distance feedforwardMax,
      Distance tolerance,
      Distance resetError) {}

  public record Heading(
      double kP,
      AngularVelocity maxVelocity,
      AngularAcceleration maxAcceleration,
      Angle feedforwardMin,
      Angle feedforwardMax,
      Angle tolerance,
      Angle resetError) {}

  public record Output(ChassisVelocities velocities, ChassisAccelerations accelerations) {}

  private static final double PERIOD = Constants.LOOP_PERIOD.in(Seconds);
  private static final TrapezoidProfile.State GOAL = new TrapezoidProfile.State(0, 0);

  private record Setpoint(double position, double velocity, double acceleration, boolean arrived) {}

  private final Config config;
  private final TrapezoidProfile.Constraints linearConstraints;
  private final TrapezoidProfile.Constraints thetaConstraints;
  private final DoubleSupplier clockSeconds;
  private final TelemetryTable telemetry;

  private boolean started;
  private double plannedSeconds;
  private double deadlineSeconds;
  private Pose2d lastEstimate;
  private Translation2d setpointTranslation;
  private double setpointLinearVelocity;
  private Rotation2d setpointHeading;
  private double setpointOmega;
  private Translation2d lastDirection = new Translation2d(1, 0);
  // Once both profiles have arrived and the pose is inside both tolerances, the command is exactly
  // zero, and it stays zero until either error is twice its tolerance, so a robot sitting on the
  // edge does not flicker the wheels. Before the profiles arrive the robot is still moving, and
  // zeroing the command there lets it coast through the target.
  private boolean held;
  private double withinToleranceSince = Double.NaN;

  public DriveToPoseController(Config config, DoubleSupplier clockSeconds, TelemetryTable log) {
    this.config = config;
    this.clockSeconds = clockSeconds;
    telemetry = log;
    linearConstraints =
        new TrapezoidProfile.Constraints(
            config.translation().maxVelocity().in(MetersPerSecond),
            config.translation().maxAcceleration().in(MetersPerSecondPerSecond));
    thetaConstraints =
        new TrapezoidProfile.Constraints(
            config.heading().maxVelocity().in(RadiansPerSecond),
            config.heading().maxAcceleration().in(RadiansPerSecondPerSecond));
  }

  public Output calculate(Pose2d current, ChassisVelocities measuredField, Pose2d target) {
    var toRobot = current.getTranslation().minus(target.getTranslation());
    // The line is re-aimed at the robot every loop, as 6328's is, except once the robot has
    // crossed the target: the line then stays put and the distance goes negative. Re-aimed there,
    // the line flips, and the profile's braking turns into a push away from the target.
    Translation2d direction;
    double distance;
    double along = toRobot.dot(lastDirection);
    if ((!started || along > 0) && toRobot.getNorm() > 1e-6) {
      distance = toRobot.getNorm();
      direction = toRobot.div(distance);
    } else {
      distance = along;
      direction = lastDirection;
    }
    lastDirection = direction;
    final double headingError = current.getRotation().minus(target.getRotation()).getRadians();

    if (!started) {
      started = true;
      deadlineSeconds = Double.NEGATIVE_INFINITY;
      seedTranslation(current, measuredField, direction);
      seedHeading(current, measuredField);
      replan(target, direction);
    }
    boolean reseeded = false;
    if (Math.abs(setpointDistance(target, direction) - distance)
        > config.translation().resetError().in(Meters)) {
      seedTranslation(current, measuredField, direction);
      reseeded = true;
    }
    if (Math.abs(current.getRotation().minus(setpointHeading).getRadians())
        > config.heading().resetError().in(Radians)) {
      seedHeading(current, measuredField);
      reseeded = true;
    }
    // Only an estimate that jumped earns a new plan's time. A robot that has fallen a reset error
    // behind its own profile re-seeds too, and that is what the timeout is for.
    if (reseeded && jumped(current)) {
      replan(target, direction);
    }
    lastEstimate = current;

    // Distance from the target, so the goal is zero and a velocity away from it is positive.
    var linear =
        step(linearConstraints, setpointDistance(target, direction), setpointLinearVelocity);
    setpointTranslation = target.getTranslation().plus(direction.times(linear.position()));
    setpointLinearVelocity = linear.velocity();

    var theta =
        step(
            thetaConstraints,
            setpointHeading.minus(target.getRotation()).getRadians(),
            setpointOmega);
    setpointHeading = target.getRotation().plus(new Rotation2d(theta.position()));
    setpointOmega = theta.velocity();

    double linearScale =
        fade(
            Math.abs(distance),
            config.translation().feedforwardMin().in(Meters),
            config.translation().feedforwardMax().in(Meters));
    double thetaScale =
        fade(
            Math.abs(headingError),
            config.heading().feedforwardMin().in(Radians),
            config.heading().feedforwardMax().in(Radians));

    double distanceRatio = Math.abs(distance) / config.translation().tolerance().in(Meters);
    double headingRatio = Math.abs(headingError) / config.heading().tolerance().in(Radians);
    held =
        held
            ? distanceRatio <= 2 && headingRatio <= 2
            : linear.arrived() && theta.arrived() && distanceRatio <= 1 && headingRatio <= 1;

    double speedAway =
        held
            ? 0
            : linear.velocity() * linearScale
                - config.translation().kP() * (distance - linear.position());
    double omega =
        held
            ? 0
            : theta.velocity() * thetaScale
                - config.heading().kP() * current.getRotation().minus(setpointHeading).getRadians();
    double accelerationAway = held ? 0 : linear.acceleration() * linearScale;
    double alpha = held ? 0 : theta.acceleration() * thetaScale;

    updateSettled(distance, headingError);
    logSetpoint(target, distance, headingError, linear, linearScale);

    var velocity = direction.times(speedAway);
    var acceleration = direction.times(accelerationAway);
    return new Output(
        new ChassisVelocities(velocity.getX(), velocity.getY(), omega),
        new ChassisAccelerations(acceleration.getX(), acceleration.getY(), alpha));
  }

  private boolean jumped(Pose2d current) {
    return lastEstimate != null
        && (current.getTranslation().getDistance(lastEstimate.getTranslation())
                > config.translation().resetError().in(Meters)
            || Math.abs(current.getRotation().minus(lastEstimate.getRotation()).getRadians())
                > config.heading().resetError().in(Radians));
  }

  private void replan(Pose2d target, Translation2d direction) {
    double seconds =
        Math.max(
            TrapezoidProfile.generate(
                    linearConstraints,
                    new TrapezoidProfile.State(
                        setpointDistance(target, direction), setpointLinearVelocity),
                    GOAL)
                .duration(),
            TrapezoidProfile.generate(
                    thetaConstraints,
                    new TrapezoidProfile.State(
                        setpointHeading.minus(target.getRotation()).getRadians(), setpointOmega),
                    GOAL)
                .duration());
    if (deadlineSeconds == Double.NEGATIVE_INFINITY) {
      plannedSeconds = seconds;
    }
    deadlineSeconds =
        Math.max(
            deadlineSeconds,
            clockSeconds.getAsDouble() + seconds + config.timeoutMargin().in(Seconds));
  }

  // Signed like the distance: negative once the setpoint is past the target on this line.
  private double setpointDistance(Pose2d target, Translation2d direction) {
    var offset = setpointTranslation.minus(target.getTranslation());
    double norm = offset.getNorm();
    return offset.dot(direction) < 0 ? -norm : norm;
  }

  private static double fade(double error, double min, double max) {
    return Math.clamp((error - min) / (max - min), 0.0, 1.0);
  }

  // Arrived when this loop's step reaches the end of the profile.
  private static Setpoint step(
      TrapezoidProfile.Constraints constraints, double position, double velocity) {
    var profile =
        TrapezoidProfile.generate(
            constraints, new TrapezoidProfile.State(position, velocity), GOAL);
    var sample = profile.sampleAt(PERIOD);
    return new Setpoint(
        sample.position, sample.velocity, sample.acceleration, profile.duration() <= PERIOD);
  }

  // Seeded with the measured velocity along the line, away from the target positive, and moving
  // away is kept rather than dropped: the profile brakes it and comes back on one plan.
  private void seedTranslation(
      Pose2d current, ChassisVelocities measuredField, Translation2d direction) {
    setpointTranslation = current.getTranslation();
    setpointLinearVelocity = new Translation2d(measuredField.vx, measuredField.vy).dot(direction);
  }

  private void seedHeading(Pose2d current, ChassisVelocities measuredField) {
    setpointHeading = current.getRotation();
    setpointOmega = measuredField.omega;
  }

  private void updateSettled(double distance, double headingError) {
    boolean within =
        Math.abs(distance) <= config.translation().tolerance().in(Meters)
            && Math.abs(headingError) <= config.heading().tolerance().in(Radians);
    if (!within) {
      withinToleranceSince = Double.NaN;
    } else if (Double.isNaN(withinToleranceSince)) {
      withinToleranceSince = clockSeconds.getAsDouble();
    }
  }

  // Within both tolerances of the estimate, and held there for the settle time.
  public boolean isSettled() {
    return !Double.isNaN(withinToleranceSince)
        && clockSeconds.getAsDouble() - withinToleranceSince >= config.settleTime().in(Seconds);
  }

  // How long the profiles planned when the first call seeded them: the longer of the two.
  public double profileSeconds() {
    return plannedSeconds;
  }

  public boolean timedOut() {
    return started && clockSeconds.getAsDouble() >= deadlineSeconds;
  }

  private void logSetpoint(
      Pose2d target, double distance, double headingError, Setpoint linear, double linearScale) {
    telemetry.log("Target", target, Pose2d.struct);
    telemetry.log("SetpointPose", new Pose2d(setpointTranslation, setpointHeading), Pose2d.struct);
    // Both errors are to the target; the profile's own setpoint is Distance and SetpointPose.
    telemetry.log("DistanceError", Meters.of(distance));
    telemetry.log("HeadingError", Radians.of(headingError));
    telemetry.log("Distance", Meters.of(linear.position()));
    telemetry.log("Velocity", MetersPerSecond.of(linear.velocity()));
    telemetry.log("FFScale", linearScale);
  }
}
