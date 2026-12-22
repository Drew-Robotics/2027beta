// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.sim.CollisionModel;
import first.robot.sim.SwerveSimConfig;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Torque;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

public final class DriveConstants {
  // The 2026 chassis's wiring, which this runs on until a 2027 one exists.
  public static final int FRONT_LEFT_DRIVE_ID = 5;
  public static final int FRONT_LEFT_STEER_ID = 6;
  public static final int FRONT_RIGHT_DRIVE_ID = 3;
  public static final int FRONT_RIGHT_STEER_ID = 4;
  public static final int BACK_LEFT_DRIVE_ID = 7;
  public static final int BACK_LEFT_STEER_ID = 8;
  public static final int BACK_RIGHT_DRIVE_ID = 1;
  public static final int BACK_RIGHT_STEER_ID = 2;
  public static final int GYRO_ID = 10;

  // REV's documented SPARK control loop period, which is not the robot's.
  public static final Time CONTROLLER_PERIOD = Milliseconds.of(1);

  // Module angle and wheel travel are what odometry consumes, so they ride at the loop period.
  // Everything else is a diagnostic and rides slower. Raising one period raises its whole frame
  // group, because the setters keep the smaller of the requested and the already-set value.
  public static final Time ODOMETRY_FRAME_PERIOD = Constants.LOOP_PERIOD;
  public static final Time FAULT_FRAME_PERIOD = Milliseconds.of(50);
  public static final Time DIAGNOSTIC_FRAME_PERIOD = Milliseconds.of(100);

  // What the applied-output frame runs at while a characterisation is reading a column off it.
  public static final Time CHARACTERISATION_FRAME_PERIOD = Constants.LOOP_PERIOD;

  // The steer encoder is seeded from the absolute sensor, and the analog has nothing to report in
  // the first milliseconds after a SPARK boots, so the seed is repeated while disabled rather than
  // taken once. Only while the module is still: a seed written mid-slew records an angle the
  // module has already left. The rate is 2026's, which is the last chassis this ran on.
  public static final Time STEER_SEED_PERIOD = Seconds.of(1);
  public static final AngularVelocity STEER_SEED_MAX_RATE = RadiansPerSecond.of(0.1);
  // Past about 5 V the Flex reads from 0 again, so a reading below about 0.1 V matches two angles.
  public static final Voltage STEER_SEED_MIN_READING = Volts.of(0.2);

  // === SDS Mk5i, off the manufacturer's layout drawing =========================================

  // The three ratios are the manufacturer's, and this robot runs R3: the 16T first-stage pinion.
  // Swapping the pinion is the only change the ratio needs, so the stages are written as their
  // tooth counts.
  public static final double DRIVE_REDUCTION = (54.0 / 16.0) * (25.0 / 32.0) * (30.0 / 15.0);
  public static final double STEER_REDUCTION = 26.0;

  // === Provisional =============================================================================
  // Nothing below this line has been measured, and no chassis exists to measure it on. Every
  // number here is a starting value that a bring-up session replaces.

  // Nominal for the 4 in wheel. Odometry wants the rolling radius under load, which is smaller.
  public static final Distance WHEEL_RADIUS = Inches.of(2);
  // Centre to centre between the two modules on an axle: TRACK_WIDTH across the robot, WHEELBASE
  // along it. Both are distances between module centres, not the frame's outside dimensions.
  public static final Distance TRACK_WIDTH = Inches.of(21.25);
  public static final Distance WHEELBASE = Inches.of(21.25);

  public static final Current DRIVE_CURRENT_LIMIT = Amps.of(60);
  public static final Current STEER_CURRENT_LIMIT = Amps.of(60);

  // Competition weight with bumpers and battery.
  public static final Mass ROBOT_MASS = Pounds.of(125);

  // The module about its steering axis, without the motor's rotor. Nobody has weighed it.
  public static final MomentOfInertia STEER_INERTIA = KilogramSquareMeters.of(0.004);

  // NEO-class; REV publishes no figure for the Vortex.
  public static final MomentOfInertia VORTEX_ROTOR_INERTIA = KilogramSquareMeters.of(0.00007);
  public static final Mass WHEEL_MASS = Kilograms.of(0.3);

  // Everything the drive motor turns, at the wheel: the rotor through the reduction and the wheel
  // as a solid disc. The robot's own mass is not in it.
  public static final MomentOfInertia DRIVE_INERTIA =
      VORTEX_ROTOR_INERTIA
          .times(DRIVE_REDUCTION * DRIVE_REDUCTION)
          .plus(
              KilogramSquareMeters.of(
                  0.5 * WHEEL_MASS.in(Kilograms) * Math.pow(WHEEL_RADIUS.in(Meters), 2)));

  // About the vertical axis through the chassis centre.
  public static final MomentOfInertia ROBOT_INERTIA = KilogramSquareMeters.of(5.5);

  // Tyre on carpet, from a ramp test of this wheel (docs/research/wheel-cof.md). Static and
  // straight; used for sliding and sideways as well.
  public static final double WHEEL_FRICTION = 2.255;

  // A constant torque against each drive wheel's rotation, there to give kS something to
  // overcome. Seeded from a rolling coefficient, not from a kS.
  public static final Torque DRIVE_ROLLING_RESISTANCE = NewtonMeters.of(0.21);
  // The same, against each module's steering.
  public static final Torque STEER_FRICTION = NewtonMeters.of(3);

  // The robot perimeter: the frame's outline at bumper height, bumpers excluded (R101).
  // [unverified]
  public static final Distance FRAME_LENGTH = Inches.of(27);
  public static final Distance FRAME_WIDTH = Inches.of(27);
  // Belly pan above the floor.
  public static final Distance FRAME_CLEARANCE = Inches.of(1.25);
  // Pool noodle, plywood backing and the slop between the backing and the frame.
  public static final Distance BUMPER_THICKNESS = Inches.of(2.5 + 0.75 + 1.0 / 16);
  public static final Distance BUMPER_HEIGHT = Inches.of(5);
  // Centred on the 2026 bumper zone, 2.5 in to 5.75 in (R405); a 5 in bumper fills it anywhere
  // from 0.75 in to 2.5 in.
  public static final Distance BUMPER_BOTTOM = Inches.of(1.625);
  // The rules' maximum (R107). [unverified]
  public static final Distance ROBOT_HEIGHT = Inches.of(30);
  // docs/research/wheel-cof.md puts slip onset near a 19-21 cm centre of mass. [unverified]
  public static final Distance CENTRE_OF_MASS_HEIGHT = Meters.of(0.20);
  // About the centre of mass. [unverified]
  public static final MomentOfInertia ROLL_INERTIA = KilogramSquareMeters.of(4);
  public static final MomentOfInertia PITCH_INERTIA = KilogramSquareMeters.of(4);
  // [unverified]
  public static final Distance WHEEL_WIDTH = Inches.of(1.5);

  // alpha-7 removed conversion factors from the SPARK outright, so every factor below is applied
  // in Java: the device reports motor rotations, RPM and volts, and nothing else.

  // The drive encoder counts motor rotations; these put every drive quantity in metres, so kV is
  // Volts per metre per second and a setpoint written here is a wheel speed.
  public static final double DRIVE_POSITION_FACTOR =
      2 * Math.PI * WHEEL_RADIUS.in(Meters) / DRIVE_REDUCTION;
  // The primary encoder reports velocity in RPM, not rotations per second.
  public static final double DRIVE_VELOCITY_FACTOR = DRIVE_POSITION_FACTOR / 60;

  // The analog's change over one module turn, as the 2026 robot measured it. [unverified] on any
  // other: measure it at bring-up (docs/research/steer-encoder-2026.md, A1).
  public static final Voltage STEER_SENSOR_SPAN = Volts.of(5.15);
  // Volts to module rotations. The analog seeds the steer encoder rather than closing a loop, so
  // this converts a reading and never a setpoint, and there is no velocity factor beside it:
  // nothing reads the analog's rate now that the loop and the characterisation take the encoder's.
  public static final double STEER_SENSOR_POSITION_FACTOR = 1 / STEER_SENSOR_SPAN.in(Volts);

  // The steer loop closes on the motor's own encoder, which counts motor rotations and reports
  // RPM. It accumulates rather than wrapping, which is what carries the shortest path.
  public static final double STEER_MOTOR_POSITION_FACTOR = 1 / STEER_REDUCTION;
  public static final double STEER_MOTOR_VELOCITY_FACTOR = STEER_MOTOR_POSITION_FACTOR / 60;

  // A module angle as the steer encoder counts it: the motor turns STEER_REDUCTION times for one
  // turn of the module, and the count is never folded back.
  public static double steerMotorRotations(double azimuthRotations) {
    return azimuthRotations / STEER_MOTOR_POSITION_FACTOR;
  }

  // Where the steer loop is told to go. The shortest path is carried as an offset on the encoder's
  // own count rather than as an angle, because Rotation2d.minus already folds a difference into
  // [-0.5, 0.5] rotations and the count has no boundary for that offset to run off the end of.
  //
  // The device cannot do this itself any more: since alpha-7 positionWrappingEnabled wraps a
  // position error over exactly one native unit, and a module turn is STEER_REDUCTION of them.
  public static double steerSetpoint(double encoderMotorRotations, Rotation2d azimuth) {
    var angle = Rotation2d.fromRotations(encoderMotorRotations * STEER_MOTOR_POSITION_FACTOR);
    return encoderMotorRotations + steerMotorRotations(azimuth.minus(angle).getRotations());
  }

  // The nameplate free speed at this reduction, not a measurement of a chassis.
  public static final LinearVelocity MAX_VELOCITY =
      MetersPerSecond.of(
          DCMotor.getNeoVortex(1).freeSpeed / DRIVE_REDUCTION * WHEEL_RADIUS.in(Meters));

  // What the planner assumed: four drive motors at the current limit through the reduction, on
  // the robot's mass, which is 2027beta.chor's tmax. The tyre's grip would allow twice this.
  public static final LinearAcceleration MAX_ACCELERATION =
      MetersPerSecondPerSecond.of(
          4
              * DCMotor.getNeoVortex(1).Kt
              * DRIVE_CURRENT_LIMIT.in(Amps)
              * DRIVE_REDUCTION
              / WHEEL_RADIUS.in(Meters)
              / ROBOT_MASS.in(Kilograms));

  // Half the diagonal between opposite modules: the radius the corner wheels travel on in a spin.
  public static final Distance DRIVE_RADIUS =
      Meters.of(Math.hypot(TRACK_WIDTH.in(Meters), WHEELBASE.in(Meters)) / 2);

  // The spin that puts the corner modules at MAX_VELOCITY. Asking for this and a translation at
  // once oversaturates the wheels, which desaturateWheelVelocities then scales back together.
  public static final AngularVelocity MAX_ANGULAR_VELOCITY =
      RadiansPerSecond.of(MAX_VELOCITY.in(MetersPerSecond) / DRIVE_RADIUS.in(Meters));

  // What full right stick asks for, which is not MAX_ANGULAR_VELOCITY. That one is the whole
  // wheel budget, so a driver holding it has nothing left to translate with and desaturation
  // halves both. A turn a second is about 44 per cent of the budget, which leaves three quarters
  // of a full translation available while spinning.
  public static final AngularVelocity DRIVER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(1);

  // The offset a used controller sits at with nobody touching it. Below this the command is
  // exactly zero, because even a small omega steers all four modules to a rotation angle.
  public static final double DRIVER_DEADBAND = 0.05;

  // The width of the soft region in the stick curve. Fitted to the curve 604 publish rather than
  // chosen: over their plotted range this reproduces it to within the width of their line.
  public static final double DRIVER_CURVE_WIDTH = 0.35;

  // Teleop's heading hold: omega = kP * error - kD * yaw rate, per second and per (rad/s). 6328's
  // gains, which they run on a drive base of this size.
  public static final double HEADING_HOLD_KP = 6.0;
  public static final double HEADING_HOLD_KD = 0.05;

  // A quarter of full right stick, so a hold that has gone wrong cannot spin the robot the way a
  // driver can.
  public static final AngularVelocity HEADING_HOLD_MAX_OMEGA = DRIVER_MAX_ANGULAR_VELOCITY.div(4);

  // How far the target may sit from the measured heading. A hit that turns the robot further drags
  // the target with it, so the hold gives way to a shove instead of swinging back through it.
  // 971's width.
  public static final Angle HEADING_HOLD_CLIP = Radians.of(0.1);

  // After the right stick is released, the heading is captured once the robot turns slower than
  // this, or once the timeout has passed, whichever is first. 254's numbers.
  public static final AngularVelocity HEADING_HOLD_CAPTURE_RATE = DegreesPerSecond.of(10);
  public static final Time HEADING_HOLD_CAPTURE_TIMEOUT = Seconds.of(0.25);

  // A SPARK told to apply a voltage holds it against battery sag, so the driver's stick means the
  // same wheel speed at the end of a match as at the start.
  public static final Voltage NOMINAL_VOLTAGE = Volts.of(12);

  // The pose estimator's trust in the wheels as standard deviations over [x, y, z, theta], so
  // larger is less trust. WPILib's own defaults, until a bring-up drives a known distance and
  // measures the drift.
  public static final Matrix<N4, N1> STATE_STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.1, 0.1);

  // A wheel this far from the rigid-body fit of the other three is slipping: three times the
  // simulated FigureEight's quiet p99.9 of 0.040 m/s. [unverified] on carpet; see ADR 0020.
  public static final LinearVelocity SLIP_RESIDUAL_LIMIT = MetersPerSecond.of(0.12);
  // Robot loops: 10 ms to flag, and held 5 ms after the wheel agrees again.
  public static final int SLIP_ONSET_CYCLES = 2;
  public static final int SLIP_HOLD_CYCLES = 1;

  // PoseEstimator3d keeps 1.5 s of odometry and drops a measurement captured longer ago, and its
  // BUFFER_DURATION is private so this cannot be read off it. The yaw-rate history and the
  // replay window both cover exactly this; a shorter one is a second staleness cutoff.
  public static final Time ESTIMATOR_BUFFER = Seconds.of(1.5);

  // A pose estimator tuned against a gyro that never wanders is tuned against a robot that does
  // not exist. Roughly a degree a minute, which is the order a Pigeon2 drifts at.
  public static final AngularVelocity GYRO_SIM_DRIFT = DegreesPerSecond.of(1.0 / 60);

  // Volts through the winding per newton at the tread, from the motor's nameplate. On a robot it
  // is SysId's kA over the mass one wheel accelerates: a quarter of the robot plus
  // DRIVE_REFLECTED_MASS.
  public static final double DRIVE_VOLTS_PER_NEWTON =
      DCMotor.getNeoVortex(1).R
          * WHEEL_RADIUS.in(Meters)
          / (DCMotor.getNeoVortex(1).Kt * DRIVE_REDUCTION);

  // What the drive motor also has to spin up, as a mass at the tread. The planner's wheel force
  // is what reaches the carpet and leaves this out.
  public static final Mass DRIVE_REFLECTED_MASS =
      Kilograms.of(DRIVE_INERTIA.in(KilogramSquareMeters) / Math.pow(WHEEL_RADIUS.in(Meters), 2));

  // The drive feedforward while following a path, handed to the SPARK as arbFeedforward beside
  // the velocity setpoint: the force the planner asked of this wheel along its rolling direction,
  // and the wheel's own acceleration along it.
  public static double driveFeedforwardVolts(
      double forceAlongNewtons, double accelerationAlongMetersPerSecondSquared) {
    return DRIVE_VOLTS_PER_NEWTON
        * (forceAlongNewtons
            + DRIVE_REFLECTED_MASS.in(Kilograms) * accelerationAlongMetersPerSecondSquared);
  }

  // A path planned at the current limit has nothing in reserve to catch up with, so a module
  // that has to swing round as the path starts costs tracking for the whole first second. The
  // follower points the modules along the path's first motion and waits this long, at most, for
  // them to get within the tolerance. Both are guesses.
  public static final Time START_ALIGNMENT_LOOK_AHEAD = Seconds.of(0.05);
  public static final Angle START_ALIGNMENT_TOLERANCE = Degrees.of(5);
  public static final Time START_ALIGNMENT_TIMEOUT = Seconds.of(0.5);

  // The module the analyser's columns come from, indexed in corner order: front left, front right,
  // back left, back right. All four are driven and this one is logged — a gain measured off one
  // powered wheel dragging three unpowered ones belongs to a machine we do not have.
  public static final int CHARACTERISED_MODULE = 0;

  public static final Velocity<VoltageUnit> DRIVE_RAMP_RATE = Volts.of(1).per(Second);
  public static final Voltage DRIVE_STEP_VOLTAGE = Volts.of(7);

  // Steer turns one module rather than a robot, and the whole of its test is the stretch before
  // break-away, so a ramp as steep as the drive's would be past the answer by the first sample.
  public static final Velocity<VoltageUnit> STEER_RAMP_RATE = Volts.of(0.25).per(Second);

  // Small because the azimuth axis has nothing in front of it — no profile, and the position
  // loop is not running during a test — so the step is a step against the stop. The upstream
  // routine's own default is 7 V, which is a drivetrain's number on a 26:1 steering stage.
  public static final Voltage STEER_STEP_VOLTAGE = Volts.of(3);

  // A characterisation is supervised on the ground, so the timeout is the safety stop rather than
  // the test length: long enough to reach break-away, short enough to walk the robot back. It is
  // also the ramp's ceiling — rate times timeout, so 5 V for drive and 1.25 V for steer — and a
  // module that breaks away above its ceiling logs a test the analyser trims down to nothing.
  //
  // It is the dynamic step's duration as well, and that is the half that costs floor: five
  // seconds at DRIVE_STEP_VOLTAGE is on the order of fifteen metres of straight line. The
  // analyser trims dynamic data to a step window it computes for itself, so a shorter run loses
  // nothing but the distance — pick the number at the first bench session, with the room measured.
  public static final Time CHARACTERISATION_TIMEOUT = Seconds.of(5);

  // Two jobs, and it is long enough for both. Long enough for the steer loop to bring a module
  // round from any angle, because a wheel still slewing turns its own drive encoder through the
  // module's coupling and that motion lands in the low-voltage samples kS is fitted from. And long
  // enough for the robot to stop, at zero volts against the motor's own back-EMF — several
  // response timescales — because a step test begun on the move spends its first samples
  // arresting, which the analyser reads as measurement delay. On R3 the wheel brakes with a
  // timescale near 0.27 s, the robot's inertia reflected through less reduction, so a second is
  // under four of them and the robot is still rolling when the step begins.
  public static final Time CHARACTERISATION_SETTLE = Seconds.of(1.5);

  // The rotation routine spins the robot on the spot, so its step is gentler than the drive's: a
  // step that translates a robot in a straight line spins it into whatever is beside it.
  public static final Velocity<VoltageUnit> ROTATION_RAMP_RATE = Volts.of(1).per(Second);
  public static final Voltage ROTATION_STEP_VOLTAGE = Volts.of(4);

  // Slow enough that the wheels do not slip, because slip is the one thing that breaks the
  // arithmetic: the measurement is wheel travel against the arc the gyro says the robot turned.
  public static final AngularVelocity WHEEL_RADIUS_OMEGA = RadiansPerSecond.of(0.1);
  public static final AngularAcceleration WHEEL_RADIUS_RAMP = RadiansPerSecondPerSecond.of(1);

  // One full turn of the robot before the estimate means anything. Below it, the fixed error in
  // where the modules were pointing at the start is a large share of the arc measured.
  public static final Angle WHEEL_RADIUS_MIN_ROTATION = Rotations.of(1);

  // Metres per second of correction per metre of error, and radians per second per radian. No path
  // has been driven on a chassis; the gains are a starting point that a bring-up replaces, and the
  // margin is the worst settling time the simulated paths take past their own duration, rounded up.
  // The pause is ADR 0011's; its ramp takes half the drive's acceleration and leaves the rest for
  // whatever the path itself plans at that point.
  public static final HolonomicPathFollower.Config PATH_FOLLOWER =
      new HolonomicPathFollower.Config(
          5.0,
          5.0,
          5.0,
          Meters.of(0.05),
          Degrees.of(2),
          Seconds.of(2),
          new HolonomicPathFollower.Pause(
              Meters.of(0.25),
              Seconds.of(0.1),
              Meters.of(0.10),
              Seconds.of(2),
              MAX_ACCELERATION.times(0.5)));

  // The limits sit well under MAX_VELOCITY, which is the nameplate, so the profile plans nothing
  // the chassis cannot do with a spin on top. The gains are a starting point: nothing has been
  // aligned on a chassis. The tolerances and the 5 mm feedforward fade are ADR 0021's.
  public static final DriveToPoseController.Config DRIVE_TO_POSE =
      new DriveToPoseController.Config(
          new DriveToPoseController.Translation(
              8.0,
              MetersPerSecond.of(3.5),
              MetersPerSecondPerSecond.of(3),
              Meters.of(0),
              Meters.of(0.005),
              Meters.of(0.01),
              Meters.of(0.3)),
          new DriveToPoseController.Heading(
              5.0,
              RadiansPerSecond.of(6),
              RadiansPerSecondPerSecond.of(15),
              Degrees.of(0.5),
              Degrees.of(3),
              Degrees.of(0.5),
              Degrees.of(15)),
          Seconds.of(0.1),
          Seconds.of(1));

  public record DriveMotorGains(double kP, double kS, double kV) {}

  // kS is the whole of steer's feedforward: kV is not applied in position mode and kA only in
  // MAXMotion, and steer takes no profile. dFilter is REVLib's derivative filter, whose javadoc
  // gives it no units and no range, so it is tuned against kD rather than after it.
  public record SteerMotorGains(double kP, double kD, double kS, double dFilter) {}

  public record ModuleGains(DriveMotorGains drive, SteerMotorGains steer) {}

  // The same gains in the units the SPARK closes its loops in, which since alpha-7 are the
  // sensors' native ones: RPM for the drive encoder and motor rotations for the steer encoder.
  // Every gain above is written against a wheel speed or a module angle, because that is what a
  // characterisation measures and what a human tunes, so the rescale happens once, here.
  //
  // kS is output volts either way, and dFilter is a filter coefficient; neither moves.
  public static ModuleGains onboardGains(ModuleGains gains) {
    return new ModuleGains(
        new DriveMotorGains(
            gains.drive().kP() * DRIVE_VELOCITY_FACTOR,
            gains.drive().kS(),
            gains.drive().kV() * DRIVE_VELOCITY_FACTOR),
        new SteerMotorGains(
            gains.steer().kP() * STEER_MOTOR_POSITION_FACTOR,
            gains.steer().kD() * STEER_MOTOR_POSITION_FACTOR,
            gains.steer().kS(),
            gains.steer().dFilter()));
  }

  // 12 V over the free speed at this reduction, so it follows a pinion swap on its own.
  private static final double NAMEPLATE_KV =
      NOMINAL_VOLTAGE.in(Volts) / MAX_VELOCITY.in(MetersPerSecond);

  // No characterisation has run. kV is the nameplate and kS is a guess; neither is a measurement.
  public static final ModuleGains REAL_GAINS =
      new ModuleGains(
          new DriveMotorGains(0.05, 0.15, NAMEPLATE_KV), new SteerMotorGains(3.0, 0.05, 0.0, 0.0));

  // Chosen so the model tracks its setpoint. These are not a prediction of the real robot's gains,
  // and turning them until a test passes turns that test into a tautology. A characterisation run
  // in simulation fits the model it was given back to itself, so a gain fitted there describes the
  // model and never the robot.
  //
  // Drive kS sits just under the model's rolling resistance, which is 0.134 V at the motor. Steer
  // kP is twelve times REAL_GAINS': at 3 a module trails a spinning setpoint by up to 49 degrees
  // and the robot veers off the stick while it turns, and at 12 the lag still costs a spinning
  // path 6 to 10 cm.
  public static final ModuleGains SIM_GAINS =
      new ModuleGains(
          new DriveMotorGains(0.05, 0.13, NAMEPLATE_KV), new SteerMotorGains(36.0, 0.0, 0.0, 0.0));

  // driveInverted flips the drive motor on the SPARK, so a positive setpoint and a positive count
  // both mean the wheel rolling forward whichever way round the motor is mounted.
  public record SwerveModuleConfig(
      String name,
      int driveId,
      boolean driveInverted,
      int steerId,
      Angle steerZeroOffset,
      Translation2d location) {}

  public record DriveConfig(
      SwerveModuleConfig frontLeft,
      SwerveModuleConfig frontRight,
      SwerveModuleConfig backLeft,
      SwerveModuleConfig backRight,
      int gyroId) {}

  private static final Distance HALF_TRACK = TRACK_WIDTH.div(2);
  private static final Distance HALF_BASE = WHEELBASE.div(2);

  // The steer offsets are stale and need a bring-up re-zero. An offset and its drive inversion
  // change together (docs/research/steer-encoder-2026.md, A4).
  public static final DriveConfig DRIVE =
      new DriveConfig(
          new SwerveModuleConfig(
              "FrontLeft",
              FRONT_LEFT_DRIVE_ID,
              false,
              FRONT_LEFT_STEER_ID,
              Radians.of(3.595),
              new Translation2d(HALF_BASE, HALF_TRACK)),
          new SwerveModuleConfig(
              "FrontRight",
              FRONT_RIGHT_DRIVE_ID,
              true,
              FRONT_RIGHT_STEER_ID,
              Radians.of(4.955),
              new Translation2d(HALF_BASE, HALF_TRACK.unaryMinus())),
          new SwerveModuleConfig(
              "BackLeft",
              BACK_LEFT_DRIVE_ID,
              false,
              BACK_LEFT_STEER_ID,
              Radians.of(1.035),
              new Translation2d(HALF_BASE.unaryMinus(), HALF_TRACK)),
          new SwerveModuleConfig(
              "BackRight",
              BACK_RIGHT_DRIVE_ID,
              true,
              BACK_RIGHT_STEER_ID,
              Radians.of(3.114),
              new Translation2d(HALF_BASE.unaryMinus(), HALF_TRACK.unaryMinus())),
          GYRO_ID);

  public static ModuleGains gains() {
    return RobotBase.isSimulation() ? SIM_GAINS : REAL_GAINS;
  }

  // A flat floor and nothing else. Drive asks for the field.
  public static SwerveSimConfig simConfig() {
    var steerInertia =
        VORTEX_ROTOR_INERTIA.times(STEER_REDUCTION * STEER_REDUCTION).plus(STEER_INERTIA);

    return new SwerveSimConfig(
        DRIVE.frontLeft().location(),
        DRIVE.frontRight().location(),
        DRIVE.backLeft().location(),
        DRIVE.backRight().location(),
        WHEEL_RADIUS,
        WHEEL_WIDTH,
        new SwerveSimConfig.Axis(
            DCMotor.getNeoVortex(1),
            DRIVE_REDUCTION,
            DRIVE_INERTIA,
            DRIVE_CURRENT_LIMIT,
            DRIVE_ROLLING_RESISTANCE),
        new SwerveSimConfig.Axis(
            DCMotor.getNeoVortex(1),
            STEER_REDUCTION,
            steerInertia,
            STEER_CURRENT_LIMIT,
            STEER_FRICTION),
        ROBOT_MASS,
        ROBOT_INERTIA,
        WHEEL_FRICTION,
        new SwerveSimConfig.Chassis(
            FRAME_LENGTH,
            FRAME_WIDTH,
            FRAME_CLEARANCE,
            BUMPER_THICKNESS,
            BUMPER_BOTTOM,
            BUMPER_HEIGHT,
            ROBOT_HEIGHT,
            CENTRE_OF_MASS_HEIGHT,
            ROLL_INERTIA,
            PITCH_INERTIA),
        CollisionModel.floor());
  }

  private DriveConstants() {}
}
