// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Volts;

import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Geometry;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.Vector2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.BatterySim;
import org.wpilib.units.measure.Voltage;

// One rigid body pushed by four wheels. Each wheel's force on the carpet is the motor's push along
// the wheel and whatever stops the slide across it, held inside a friction circle; a wheel that
// leaves the circle slips and runs on its own speed until it meets the ground's again.
public final class SwerveDriveSim {
  private static final int MODULES = 4;
  private static final double GRAVITY = 9.80665;
  // Below this a speed is treated as stopped, in rad/s at the wheel and m/s at the tread.
  private static final double STOPPED = 1e-6;
  // Halves a 12 V bracket to under a microvolt.
  private static final int RAIL_ITERATIONS = 24;

  private final SimWorld world;
  private final Body body = new Body();
  private final Translation2d[] locations;
  private final DCMotor driveMotor;
  private final DCMotor steerMotor;
  private final double driveReduction;
  private final double steerReduction;
  private final double driveInertia;
  private final double steerInertia;
  private final double driveCurrentLimit;
  private final double steerCurrentLimit;
  private final double rollingResistance;
  private final double steerFriction;
  private final double wheelRadius;
  // The share of the chassis one wheel is taken to carry and to move.
  private final double quarterMass;
  private final double maxGrip;

  private final double[] wheelPosition = new double[MODULES];
  private final double[] wheelSpeed = new double[MODULES];
  private final double[] wheelAcceleration = new double[MODULES];
  private final double[] azimuth = new double[MODULES];
  private final double[] azimuthRate = new double[MODULES];
  private final boolean[] slipping = new boolean[MODULES];
  private final double[] driveAppliedVolts = new double[MODULES];
  private final double[] steerAppliedVolts = new double[MODULES];

  private double batteryVolts = BatterySim.calculateDefaultBatteryLoadedVoltage();
  private double appliedRailVolts = batteryVolts;

  public SwerveDriveSim(SwerveSimConfig config) {
    this(config, new SimWorld());
  }

  SwerveDriveSim(SwerveSimConfig config, SimWorld world) {
    this.world = world;
    locations = config.moduleLocations();
    wheelRadius = config.wheelRadius().in(Meters);
    driveMotor = config.drive().motor();
    steerMotor = config.steer().motor();
    driveReduction = config.drive().reduction();
    steerReduction = config.steer().reduction();
    driveInertia = config.drive().inertia().in(KilogramSquareMeters);
    steerInertia = config.steer().inertia().in(KilogramSquareMeters);
    driveCurrentLimit = config.drive().currentLimit().in(Amps);
    steerCurrentLimit = config.steer().currentLimit().in(Amps);
    rollingResistance = config.drive().friction().in(NewtonMeters);
    steerFriction = config.steer().friction().in(NewtonMeters);

    double mass = config.mass().in(Kilograms);
    quarterMass = mass / MODULES;
    // Static load. Weight transfer is left out, so a straight launch never slips.
    maxGrip = config.wheelFriction() * quarterMass * GRAVITY;

    config
        .boundary()
        .ifPresent(
            boundary -> {
              SimWorld.setWallContact(
                  body.addFixture(
                      Geometry.createRectangle(
                          boundary.bumperLength().in(Meters), boundary.bumperWidth().in(Meters))));
              world.addBoundary(
                  boundary.fieldLength().in(Meters), boundary.fieldWidth().in(Meters));
            });
    body.setMass(new Mass(new Vector2(), mass, config.inertia().in(KilogramSquareMeters)));
    // dyn4j's defaults are not zero, and damping resists a sideways shove the same as rolling.
    body.setLinearDamping(0);
    body.setAngularDamping(0);
    world.add(body);
  }

  // Advances the whole simulation by exactly dtSeconds, in one engine step.
  public SimModuleState[] update(double[] driveVolts, double[] steerVolts, double dtSeconds) {
    batteryVolts = solveRail(driveVolts, steerVolts);
    appliedRailVolts = batteryVolts;
    for (int i = 0; i < MODULES; i++) {
      driveAppliedVolts[i] =
          applied(driveMotor, driveCurrentLimit, driveVolts[i], driveMotorSpeed(i), batteryVolts);
      steerAppliedVolts[i] =
          applied(steerMotor, steerCurrentLimit, steerVolts[i], steerMotorSpeed(i), batteryVolts);
    }

    pushChassis(dtSeconds);
    world.step(dtSeconds);

    for (int i = 0; i < MODULES; i++) {
      if (!slipping[i]) {
        // A gripping wheel turns at the speed the ground passes under it.
        double speed = contact(i).groundAlong() / wheelRadius;
        wheelAcceleration[i] = (speed - wheelSpeed[i]) / dtSeconds;
        wheelSpeed[i] = speed;
      }
      wheelPosition[i] += wheelSpeed[i] * dtSeconds;
      turnModule(i, dtSeconds);
    }
    return moduleStates();
  }

  public SimModuleState[] moduleStates() {
    var states = new SimModuleState[MODULES];
    for (int i = 0; i < MODULES; i++) {
      states[i] =
          new SimModuleState(
              wheelPosition[i],
              wheelSpeed[i],
              azimuth[i],
              azimuthRate[i],
              slipping[i],
              driveAppliedVolts[i],
              steerAppliedVolts[i]);
    }
    return states;
  }

  // A full stop, then a placement. Wheel rotations and azimuths are kept so no encoder jumps.
  public void resetPose(Pose2d pose) {
    body.setLinearVelocity(0, 0);
    body.setAngularVelocity(0);
    body.clearAccumulatedForce();
    body.clearAccumulatedTorque();
    body.getTransform().setTranslation(pose.getX(), pose.getY());
    body.getTransform().setRotation(pose.getRotation().getRadians());
    for (int i = 0; i < MODULES; i++) {
      wheelSpeed[i] = 0;
      wheelAcceleration[i] = 0;
      azimuthRate[i] = 0;
      slipping[i] = false;
    }
    body.setAtRest(false);
  }

  public Pose2d truePose() {
    var transform = body.getTransform();
    return new Pose2d(
        transform.getTranslationX(),
        transform.getTranslationY(),
        new Rotation2d(transform.getRotationAngle()));
  }

  // Robot-relative.
  public ChassisVelocities trueVelocity() {
    double heading = body.getTransform().getRotationAngle();
    var linear = body.getLinearVelocity();
    return new ChassisVelocities(
        linear.x * Math.cos(heading) + linear.y * Math.sin(heading),
        -linear.x * Math.sin(heading) + linear.y * Math.cos(heading),
        body.getAngularVelocity());
  }

  public Voltage batteryVoltage() {
    return Volts.of(batteryVolts);
  }

  // The rail the last step's applied volts were clamped against, which is the one before that
  // step's sag. Dividing them by any other number can put an applied output outside [-1, 1],
  // where no duty cycle goes.
  public Voltage appliedRailVoltage() {
    return Volts.of(appliedRailVolts);
  }

  // Where one wheel meets the carpet, in the field frame: its lever arm about the chassis centre,
  // the direction it rolls in, and the ground's velocity under it along and across that.
  private record Contact(
      double armX,
      double armY,
      double alongX,
      double alongY,
      double groundAlong,
      double groundAcross) {}

  private Contact contact(int i) {
    double heading = body.getTransform().getRotationAngle();
    var linear = body.getLinearVelocity();
    double omega = body.getAngularVelocity();
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    double armX = locations[i].getX() * cos - locations[i].getY() * sin;
    double armY = locations[i].getX() * sin + locations[i].getY() * cos;
    double groundX = linear.x - omega * armY;
    double groundY = linear.y + omega * armX;
    double alongX = Math.cos(heading + azimuth[i]);
    double alongY = Math.sin(heading + azimuth[i]);
    return new Contact(
        armX,
        armY,
        alongX,
        alongY,
        groundX * alongX + groundY * alongY,
        -groundX * alongY + groundY * alongX);
  }

  private void pushChassis(double dt) {
    double forceX = 0;
    double forceY = 0;
    double torque = 0;
    for (int i = 0; i < MODULES; i++) {
      var contact = contact(i);
      double motorTorque =
          driveMotor.Kt
              * driveMotor.getCurrent(driveMotorSpeed(i), driveAppliedVolts[i])
              * driveReduction;
      double axleTorque = motorTorque - rollingResistanceOn(i, motorTorque);
      double along =
          slipping[i]
              ? slippingDemand(i, axleTorque, contact.groundAlong(), dt)
              : grippingDemand(i, motorTorque, contact.groundAlong(), dt);
      // What would stop this wheel's sideways slide within this sub-step.
      double across = -quarterMass * contact.groundAcross() / dt;

      slipping[i] = Math.hypot(along, across) > maxGrip;
      if (slipping[i]) {
        along = slidingForceAlong(i, along, contact);
        // Rounding can leave the along force a hair outside the circle.
        double gripLeft = Math.sqrt(Math.max(0, maxGrip * maxGrip - along * along));
        across = Math.copySign(Math.min(Math.abs(across), gripLeft), across);
        // Off the ground's speed, the wheel answers only to its own axle.
        wheelSpeed[i] += (axleTorque - along * wheelRadius) / driveInertia * dt;
        wheelAcceleration[i] = 0;
      }

      double fx = along * contact.alongX() - across * contact.alongY();
      double fy = along * contact.alongY() + across * contact.alongX();
      forceX += fx;
      forceY += fy;
      torque += contact.armX() * fy - contact.armY() * fx;
    }

    // Any applied force wakes a body at rest, so a chassis with nothing to push with applies none.
    if (forceX != 0 || forceY != 0) {
      body.applyForce(new Vector2(forceX, forceY));
    }
    if (torque != 0) {
      body.applyTorque(torque);
    }
  }

  // A constant torque against the wheel's rotation. At a standstill it holds against the motor up
  // to its own size and no further.
  private double rollingResistanceOn(int i, double motorTorque) {
    return Math.abs(wheelSpeed[i]) > STOPPED
        ? Math.copySign(rollingResistance, wheelSpeed[i])
        : Math.clamp(motorTorque, -rollingResistance, rollingResistance);
  }

  // The force a gripping wheel asks of the carpet along its rolling direction. The rotor's own
  // inertia is charged against the push, one sub-step late.
  private double grippingDemand(int i, double motorTorque, double groundAlong, double dt) {
    double push = (motorTorque - driveInertia * wheelAcceleration[i]) / wheelRadius;
    double resistance = rollingResistance / wheelRadius;
    double afterPush = groundAlong + push * dt / quarterMass;
    // The resistance can stop the wheel rolling but cannot push it back through zero.
    if (quarterMass * Math.abs(afterPush) / dt <= resistance) {
      return -quarterMass * groundAlong / dt;
    }
    return push - Math.copySign(resistance, afterPush);
  }

  // The force that would bring a slipping wheel's tread back to the ground's speed within this
  // sub-step. Inside the friction circle, the wheel grips again.
  private double slippingDemand(int i, double axleTorque, double groundAlong, double dt) {
    double slipSpeed = wheelSpeed[i] * wheelRadius - groundAlong;
    return axleTorque / wheelRadius + driveInertia / (wheelRadius * wheelRadius) * slipSpeed / dt;
  }

  // A sliding tyre's force opposes its slip velocity, and never by more than was demanded. Scaling
  // the along and across demands back in proportion instead weighs the wheel's own slip against a
  // quarter of the robot, and a wheel sliding sideways then spins free of the ground.
  private double slidingForceAlong(int i, double demand, Contact contact) {
    double slipAlong = wheelSpeed[i] * wheelRadius - contact.groundAlong();
    double slip = Math.hypot(slipAlong, contact.groundAcross());
    double opposing = slip > STOPPED ? maxGrip * slipAlong / slip : 0;
    boolean sameWay = demand * opposing >= 0;
    return sameWay && Math.abs(demand) > Math.abs(opposing)
        ? opposing
        : Math.clamp(demand, -maxGrip, maxGrip);
  }

  private void turnModule(int i, double dt) {
    double motorTorque =
        steerMotor.Kt
            * steerMotor.getCurrent(steerMotorSpeed(i), steerAppliedVolts[i])
            * steerReduction;
    double rateAfterMotor = azimuthRate[i] + motorTorque / steerInertia * dt;
    // The friction can stop the module turning but cannot turn it back through zero.
    boolean stopped = steerInertia * Math.abs(rateAfterMotor) / dt <= steerFriction;
    azimuthRate[i] =
        stopped
            ? 0
            : rateAfterMotor - Math.copySign(steerFriction / steerInertia * dt, rateAfterMotor);
    azimuth[i] += azimuthRate[i] * dt;
  }

  private double driveMotorSpeed(int i) {
    return wheelSpeed[i] * driveReduction;
  }

  private double steerMotorSpeed(int i) {
    return azimuthRate[i] * steerReduction;
  }

  // The controller's configured current limit. It works by cutting the duty cycle back toward
  // zero and cannot push it past zero, so it does not limit a braking current: zero volts in
  // brake mode is shorted windings, limit or no limit. [unverified] against a SPARK.
  private static double applied(
      DCMotor motor, double currentLimit, double volts, double motorSpeed, double rail) {
    double backEmf = motorSpeed / motor.Kv;
    double span = currentLimit * motor.R;
    double limited = Math.clamp(volts, backEmf - span, backEmf + span);
    // Not Math.clamp: a commanded -0.0 makes its bounds 0.0 > -0.0, which it rejects.
    double cutBack = Math.max(Math.min(volts, 0), Math.min(limited, Math.max(volts, 0)));
    return Math.clamp(cutBack, -rail, rail);
  }

  // The rail and the draw decide each other, so the rail is the one where they agree. Taking the
  // draw from the step before instead is a loop whose gain is the motors' combined conductance
  // over the pack's: four drives at full duty through 20 milliohms is about 1.4, so every step
  // overcorrects the last and the rail rings between the sag and the nominal on alternate steps.
  //
  // Bisection, because the draw only grows as the rail rises and the root is bracketed by a dead
  // rail, which draws nothing, and the nominal, which cannot be exceeded.
  private double solveRail(double[] driveVolts, double[] steerVolts) {
    double low = 0;
    double high = BatterySim.calculateDefaultBatteryLoadedVoltage();
    for (int iteration = 0; iteration < RAIL_ITERATIONS; iteration++) {
      double rail = (low + high) / 2;
      double loaded =
          BatterySim.calculateDefaultBatteryLoadedVoltage(currents(driveVolts, steerVolts, rail));
      if (loaded > rail) {
        low = rail;
      } else {
        high = rail;
      }
    }
    return low;
  }

  private double[] currents(double[] driveVolts, double[] steerVolts, double rail) {
    var currents = new double[MODULES * 2];
    for (int i = 0; i < MODULES; i++) {
      currents[i] =
          supplyCurrent(driveMotor, driveCurrentLimit, driveVolts[i], driveMotorSpeed(i), rail);
      currents[MODULES + i] =
          supplyCurrent(steerMotor, steerCurrentLimit, steerVolts[i], steerMotorSpeed(i), rail);
    }
    return currents;
  }

  // What the battery sees, not what the winding sees. A half-bridge is a DC-DC converter: it
  // trades the rail's volts for the motor's amps, so a motor held at its current limit down at a
  // couple of volts costs the pack a fraction of that current. A braking motor is credited as
  // nothing rather than as charge, because a battery that gains voltage under braking accelerates
  // out of a stop better than the robot ever will.
  private static double supplyCurrent(
      DCMotor motor, double currentLimit, double volts, double motorSpeed, double rail) {
    double appliedVolts = applied(motor, currentLimit, volts, motorSpeed, rail);
    double motorAmps = motor.getCurrent(motorSpeed, appliedVolts) * Math.signum(appliedVolts);
    if (motorAmps <= 0 || rail == 0) {
      return 0;
    }
    return motorAmps * Math.abs(appliedVolts) / rail;
  }
}
