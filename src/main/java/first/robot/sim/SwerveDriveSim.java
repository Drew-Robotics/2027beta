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

import java.util.Arrays;
import java.util.List;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.BatterySim;
import org.wpilib.units.measure.Voltage;

// One rigid body in 3D on four wheels. Each wheel is its tread swept down onto the field, a stiff
// spring on that sweep is the wheel's load, and the wheel pushes the chassis in the plane of the
// ground under it, inside a friction circle sized by that load. A wheel that leaves the circle
// slips and runs on its own speed until it meets the ground's again.
public final class SwerveDriveSim {
  private static final int MODULES = 4;
  // Below this a speed is treated as stopped, in rad/s at the wheel and m/s at the tread.
  private static final double STOPPED = 1e-6;
  // Halves a 12 V bracket to under a microvolt.
  private static final int RAIL_ITERATIONS = 24;
  private static final int SOLVER_ITERATIONS = 20;
  // Eight tyre rows push a chassis that moves in three ways, so the rows alone leave two wheels
  // free to squeeze each other with any force at all. Each tyre gives a little, as a tyre does,
  // and gives less the more load it carries, so the loaded wheels take more of the work and the
  // answer is the one with no squeeze. At its static load a tyre gives as much as the whole
  // chassis does.
  private static final double TYRE_GIVE = 1.0;
  // Tyre and module compliance: about 2 mm of static sag per wheel, damped near 0.6 of critical.
  // [unverified]
  private static final double WHEEL_STIFFNESS = 75_000;
  static final double WHEEL_DAMPING = 1_200;
  // The sweep starts this far above the axle, so a wheel already into a ramp still finds it.
  private static final double CAST_LIFT = 0.15;
  // And reaches this far below where the tread would rest, so a wheel just off the ground is seen.
  private static final double CAST_REACH = 0.05;
  // Bumper fabric and belly pan on the field, not a tyre. Both [unverified].
  private static final double FIELD_FRICTION = 0.3;
  private static final double FIELD_RESTITUTION = 0.1;

  private final JoltWorld world;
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
  private final double wheelFriction;
  private final double mass;
  private final double centreOfMassHeight;
  private final double inverseYawInertia;
  private final double staticSag;
  private final double staticLoad;

  // {x, y, z, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz}; see JoltWorld.read.
  private final double[] body = new double[13];
  // Body to field, row major.
  private final double[] rot = new double[9];
  private final double[] centreOfMass = new double[3];
  private final double[] hit = new double[8];

  private final double[] wheelPosition = new double[MODULES];
  private final double[] wheelSpeed = new double[MODULES];
  private final double[] wheelAcceleration = new double[MODULES];
  private final double[] azimuth = new double[MODULES];
  private final double[] azimuthRate = new double[MODULES];
  private final boolean[] slipping = new boolean[MODULES];
  private final double[] driveAppliedVolts = new double[MODULES];
  private final double[] steerAppliedVolts = new double[MODULES];
  private final double[] axleTorque = new double[MODULES];
  private final double[] velocity = new double[3];
  private final double[] scratchArm = new double[3];
  private final double[] freeVelocity = new double[2 * MODULES];
  private final Rows rows = new Rows();
  private final double[] supplyCurrents = new double[MODULES * 2];
  private final Wheel[] wheels = new Wheel[MODULES];

  private final double[] externalForce = new double[3];
  private final double[] externalArm = new double[3];
  private double externalAtX;
  private double externalAtY;
  private double externalSecondsLeft;

  private double batteryVolts = BatterySim.calculateDefaultBatteryLoadedVoltage();
  private double appliedRailVolts = batteryVolts;

  public SwerveDriveSim(SwerveSimConfig config) {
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
    wheelFriction = config.wheelFriction();
    mass = config.mass().in(Kilograms);
    staticLoad = mass / MODULES * JoltWorld.GRAVITY;
    staticSag = staticLoad / WHEEL_STIFFNESS;

    var chassis = config.chassis();
    centreOfMassHeight = chassis.centreOfMassHeight().in(Meters);
    double yawInertia = config.inertia().in(KilogramSquareMeters);
    inverseYawInertia = 1 / yawInertia;
    for (int i = 0; i < MODULES; i++) {
      wheels[i] = new Wheel();
    }

    world =
        new JoltWorld(
            config.field(),
            new JoltWorld.Chassis(
                mass,
                yawInertia,
                chassis.frameLength().in(Meters),
                chassis.frameWidth().in(Meters),
                chassis.frameClearance().in(Meters),
                chassis.bumperThickness().in(Meters),
                chassis.bumperBottom().in(Meters),
                chassis.bumperHeight().in(Meters),
                chassis.height().in(Meters),
                centreOfMassHeight,
                chassis.rollInertia().in(KilogramSquareMeters),
                chassis.pitchInertia().in(KilogramSquareMeters),
                wheelRadius,
                config.wheelWidth().in(Meters)),
            FIELD_FRICTION,
            FIELD_RESTITUTION);
    readBody();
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

    readBody();
    for (int i = 0; i < MODULES; i++) {
      touchDown(i);
    }
    pushChassis(dtSeconds);
    pushExternally(dtSeconds);
    world.step(dtSeconds);
    readBody();

    for (int i = 0; i < MODULES; i++) {
      if (!slipping[i]) {
        // A gripping wheel turns at the speed the ground passes under it.
        double speed = groundAlongAfterStep(wheels[i]) / wheelRadius;
        wheelAcceleration[i] = (speed - wheelSpeed[i]) / dtSeconds;
        wheelSpeed[i] = speed;
      }
      wheelPosition[i] += wheelSpeed[i] * dtSeconds;
      turnModule(i, dtSeconds);
    }
    return moduleStates();
  }

  // Newtons in the field frame, level, at the centre of mass, for the next `seconds` of updates: a
  // defender, or a wall that is not on the field. It replaces any push still running.
  public void applyExternalForce(double fx, double fy, double seconds) {
    applyExternalForce(fx, fy, 0, 0, seconds);
  }

  // As above, but at a robot-relative point (metres from the centre of mass, at its height), so an
  // off-centre hit also turns the robot.
  public void applyExternalForce(double fx, double fy, double atX, double atY, double seconds) {
    externalForce[0] = fx;
    externalForce[1] = fy;
    externalAtX = atX;
    externalAtY = atY;
    externalSecondsLeft = seconds;
    aimExternalPush();
  }

  private boolean pushedExternally() {
    return externalSecondsLeft > 1e-9;
  }

  private void pushExternally(double dt) {
    if (!pushedExternally()) {
      return;
    }
    double[] f = externalForce;
    double[] arm = externalArm;
    world.push(
        f[0],
        f[1],
        0,
        centreOfMass[0] + arm[0],
        centreOfMass[1] + arm[1],
        centreOfMass[2] + arm[2]);
    externalSecondsLeft -= dt;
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

  // A full stop, then a placement, level on the floor. Wheel rotations and azimuths are kept so no
  // encoder jumps.
  public void resetPose(Pose2d pose) {
    world.place(pose.getX(), pose.getY(), 0, pose.getRotation().getRadians());
    for (int i = 0; i < MODULES; i++) {
      wheelSpeed[i] = 0;
      wheelAcceleration[i] = 0;
      azimuthRate[i] = 0;
      slipping[i] = false;
      wheels[i].load = 0;
    }
    readBody();
  }

  // The point on the floor under the chassis centre, when the chassis is level on flat ground.
  public Pose3d truePose() {
    return new Pose3d(body[0], body[1], body[2], trueAttitude());
  }

  // Which tags a camera at this field pose sees, through the field but never the chassis.
  public TagSighting sightTags(CameraView camera, List<FieldTag> tags) {
    return TagSight.look(world, camera, tags);
  }

  // WPILib's convention: nose-up is negative pitch.
  public Rotation3d trueAttitude() {
    return new Rotation3d(new Quaternion(body[6], body[3], body[4], body[5]));
  }

  // Robot-relative.
  public ChassisVelocities trueVelocity() {
    double heading = heading();
    double vx = body[7];
    double vy = body[8];
    return new ChassisVelocities(
        vx * Math.cos(heading) + vy * Math.sin(heading),
        -vx * Math.sin(heading) + vy * Math.cos(heading),
        body[12]);
  }

  // Newtons per wheel, in moduleLocations() order, from the last step.
  public double[] wheelLoads() {
    var loads = new double[MODULES];
    for (int i = 0; i < MODULES; i++) {
      loads[i] = wheels[i].load;
    }
    return loads;
  }

  // The frame or a bumper on the field, rather than only the wheels.
  public boolean chassisTouchesField() {
    return world.chassisTouchesField();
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

  private double heading() {
    return Math.atan2(rot[3], rot[0]);
  }

  private void readBody() {
    world.read(body);
    double x = body[3];
    double y = body[4];
    double z = body[5];
    double w = body[6];
    rot[0] = 1 - 2 * (y * y + z * z);
    rot[1] = 2 * (x * y - z * w);
    rot[2] = 2 * (x * z + y * w);
    rot[3] = 2 * (x * y + z * w);
    rot[4] = 1 - 2 * (x * x + z * z);
    rot[5] = 2 * (y * z - x * w);
    rot[6] = 2 * (x * z - y * w);
    rot[7] = 2 * (y * z + x * w);
    rot[8] = 1 - 2 * (x * x + y * y);
    centreOfMass[0] = body[0] + rot[2] * centreOfMassHeight;
    centreOfMass[1] = body[1] + rot[5] * centreOfMassHeight;
    centreOfMass[2] = body[2] + rot[8] * centreOfMassHeight;
    aimExternalPush();
  }

  private void aimExternalPush() {
    externalArm[0] = rot[0] * externalAtX + rot[1] * externalAtY;
    externalArm[1] = rot[3] * externalAtX + rot[4] * externalAtY;
    externalArm[2] = rot[6] * externalAtX + rot[7] * externalAtY;
  }

  // Where one wheel meets the field this sub-step, in the field frame: the point, the ground's
  // normal there, the directions the tyre pushes in along that ground, and the load.
  private static final class Wheel {
    final double[] point = new double[3];
    // The point in the body's frame, from the body origin, to find it again after the step.
    final double[] pointInBody = new double[3];
    final double[] arm = new double[3];
    final double[] normal = new double[3];
    final double[] along = new double[3];
    final double[] across = new double[3];
    double load;
    double groundAlong;
    double groundAcross;
  }

  private void touchDown(int i) {
    var wheel = wheels[i];
    double lx = locations[i].getX();
    double ly = locations[i].getY();
    double upX = rot[2];
    double upY = rot[5];
    double upZ = rot[8];
    double length = CAST_LIFT + staticSag + CAST_REACH;
    double startX = body[0] + rx(lx, ly, wheelRadius) + upX * CAST_LIFT;
    double startY = body[1] + ry(lx, ly, wheelRadius) + upY * CAST_LIFT;
    double startZ = body[2] + rz(lx, ly, wheelRadius) + upZ * CAST_LIFT;
    // The module's azimuth about the chassis's own up, so the tread's axle is local Y turned by it.
    double half = azimuth[i] / 2;
    double sz = Math.sin(half);
    double cz = Math.cos(half);
    double qx = body[3] * cz + body[4] * sz;
    double qy = body[4] * cz - body[3] * sz;
    double qz = body[5] * cz + body[6] * sz;
    double qw = body[6] * cz - body[5] * sz;
    boolean touching =
        world.castWheel(
            startX,
            startY,
            startZ,
            qx,
            qy,
            qz,
            qw,
            -upX * length,
            -upY * length,
            -upZ * length,
            hit);
    // How far the tread is pushed up past where it would sit with the axle at its rest height.
    double pushedUp =
        !touching ? -1 : hit[0] > 0 ? CAST_LIFT - hit[0] * length : CAST_LIFT + hit[7];
    double compression = pushedUp + staticSag;
    if (compression <= 0) {
      wheel.load = 0;
      return;
    }

    final double flip = hit[1] * upX + hit[2] * upY + hit[3] * upZ < 0 ? -1 : 1;
    // Flat ground meets the tread along a line, and the cast reports either end of it, so the
    // point is moved along the axle onto the tread's middle.
    double travelled = hit[0] > 0 ? hit[0] * length : 0;
    double c = Math.cos(azimuth[i]);
    double s = Math.sin(azimuth[i]);
    double axleX = rx(-s, c, 0);
    double axleY = ry(-s, c, 0);
    double axleZ = rz(-s, c, 0);
    double offAxle =
        (hit[4] - (startX - upX * travelled)) * axleX
            + (hit[5] - (startY - upY * travelled)) * axleY
            + (hit[6] - (startZ - upZ * travelled)) * axleZ;
    wheel.point[0] = hit[4] - offAxle * axleX;
    wheel.point[1] = hit[5] - offAxle * axleY;
    wheel.point[2] = hit[6] - offAxle * axleZ;
    for (int k = 0; k < 3; k++) {
      wheel.normal[k] = flip * hit[1 + k];
      wheel.arm[k] = wheel.point[k] - centreOfMass[k];
    }
    double dx = wheel.point[0] - body[0];
    double dy = wheel.point[1] - body[1];
    double dz = wheel.point[2] - body[2];
    wheel.pointInBody[0] = rot[0] * dx + rot[3] * dy + rot[6] * dz;
    wheel.pointInBody[1] = rot[1] * dx + rot[4] * dy + rot[7] * dz;
    wheel.pointInBody[2] = rot[2] * dx + rot[5] * dy + rot[8] * dz;

    // The tyre rolls where the module points, laid onto the ground under it.
    double[] n = wheel.normal;
    double rollX = rx(c, s, 0);
    double rollY = ry(c, s, 0);
    double rollZ = rz(c, s, 0);
    double intoGround = rollX * n[0] + rollY * n[1] + rollZ * n[2];
    setUnit(
        wheel.along,
        rollX - intoGround * n[0],
        rollY - intoGround * n[1],
        rollZ - intoGround * n[2]);
    double[] a = wheel.along;
    setUnit(
        wheel.across,
        n[1] * a[2] - n[2] * a[1],
        n[2] * a[0] - n[0] * a[2],
        n[0] * a[1] - n[1] * a[0]);

    double[] v = pointVelocity(wheel.arm);
    // The tread's speed into the ground, which is the spring's compression rate. Taken from the
    // body rather than from the last sub-step's compression, so the first sub-step on is damped.
    double closing = -(v[0] * n[0] + v[1] * n[1] + v[2] * n[2]);
    wheel.load = Math.max(0, WHEEL_STIFFNESS * compression + WHEEL_DAMPING * closing);
    wheel.groundAlong = dot(v, wheel.along);
    wheel.groundAcross = dot(v, wheel.across);
  }

  private double groundAlongAfterStep(Wheel wheel) {
    double[] p = wheel.pointInBody;
    double[] arm = scratchArm;
    arm[0] = body[0] + rx(p[0], p[1], p[2]) - centreOfMass[0];
    arm[1] = body[1] + ry(p[0], p[1], p[2]) - centreOfMass[1];
    arm[2] = body[2] + rz(p[0], p[1], p[2]) - centreOfMass[2];
    return dot(pointVelocity(arm), wheel.along);
  }

  // Into a scratch array the caller reads before the next call: the plant allocates nothing per
  // step, or the Pi's collector shows in the loop's tail.
  private double[] pointVelocity(double[] arm) {
    double wx = body[10];
    double wy = body[11];
    double wz = body[12];
    velocity[0] = body[7] + wy * arm[2] - wz * arm[1];
    velocity[1] = body[8] + wz * arm[0] - wx * arm[2];
    velocity[2] = body[9] + wx * arm[1] - wy * arm[0];
    return velocity;
  }

  // The four tyres act on one body, so what one wheel needs to stop sliding depends on what the
  // other three are doing. The along and across forces are solved together against the chassis's
  // whole mass and inertia, each wheel held to its friction circle.
  private void pushChassis(double dt) {
    rows.clear();
    for (int i = 0; i < MODULES; i++) {
      var wheel = wheels[i];
      double motorTorque =
          driveMotor.Kt
              * driveMotor.getCurrent(driveMotorSpeed(i), driveAppliedVolts[i])
              * driveReduction;
      axleTorque[i] = motorTorque - rollingResistanceOn(i, motorTorque);
      if (wheel.load == 0) {
        // In the air: the wheel answers only to its own axle.
        slipping[i] = true;
        wheelSpeed[i] += axleTorque[i] / driveInertia * dt;
        wheelAcceleration[i] = 0;
        continue;
      }
      if (slipping[i]) {
        rows.given(i, false, slippingDemand(i, axleTorque[i], wheel.groundAlong, dt));
      } else {
        // The rotor's own inertia is charged against the push, one sub-step late. The rolling
        // resistance can stop the wheel rolling but cannot push it back through zero.
        double push = (motorTorque - driveInertia * wheelAcceleration[i]) / wheelRadius;
        double resistance = rollingResistance / wheelRadius;
        rows.stop(i, false, push - resistance, push + resistance);
      }
      rows.stop(i, true, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY);
    }

    double[] free = freeVelocities(dt);
    rows.solve(free, dt);

    boolean anySlipped = false;
    for (int i = 0; i < MODULES; i++) {
      var wheel = wheels[i];
      if (wheel.load == 0) {
        continue;
      }
      double maxGrip = wheelFriction * wheel.load;
      int alongRow = rows.rowOf(i, false);
      int acrossRow = rows.rowOf(i, true);
      double along = rows.force[alongRow];
      double across = rows.force[acrossRow];
      slipping[i] = Math.hypot(along, across) > maxGrip;
      if (slipping[i]) {
        anySlipped = true;
        along = slidingForceAlong(i, along, maxGrip);
        // Rounding can leave the along force a hair outside the circle.
        double gripLeft = Math.sqrt(Math.max(0, maxGrip * maxGrip - along * along));
        across = Math.copySign(Math.min(Math.abs(across), gripLeft), across);
        rows.fix(alongRow, along);
        rows.fix(acrossRow, across);
        // Off the ground's speed, the wheel answers only to its own axle.
        wheelSpeed[i] += (axleTorque[i] - along * wheelRadius) / driveInertia * dt;
        wheelAcceleration[i] = 0;
      }
    }
    // The wheels still gripping take up what the slipping ones no longer hold.
    if (anySlipped) {
      rows.solve(free, dt);
    }

    for (int i = 0; i < MODULES; i++) {
      var wheel = wheels[i];
      if (wheel.load == 0) {
        continue;
      }
      double along = rows.force[rows.rowOf(i, false)];
      double across = rows.force[rows.rowOf(i, true)];
      if (!slipping[i]) {
        // A gripping wheel the others have loaded past its circle is held at the circle's edge.
        double maxGrip = wheelFriction * wheel.load;
        double scale = Math.min(1, maxGrip / Math.max(Math.hypot(along, across), STOPPED));
        along *= scale;
        across *= scale;
      }
      double[] a = wheel.along;
      double[] c = wheel.across;
      double[] n = wheel.normal;
      world.push(
          along * a[0] + across * c[0] + wheel.load * n[0],
          along * a[1] + across * c[1] + wheel.load * n[1],
          along * a[2] + across * c[2] + wheel.load * n[2],
          wheel.point[0],
          wheel.point[1],
          wheel.point[2]);
    }
  }

  // Each row's velocity at the end of the sub-step if the tyres pushed along nothing: gravity and
  // the wheel loads still act.
  private double[] freeVelocities(double dt) {
    // The tyres hold against an outside push in the same solve, not one sub-step after it lands.
    double forceX = 0;
    double forceY = 0;
    double forceZ = -mass * JoltWorld.GRAVITY;
    double yawTorque = 0;
    if (pushedExternally()) {
      forceX += externalForce[0];
      forceY += externalForce[1];
      yawTorque += yawLever(externalArm, externalForce);
    }
    for (var wheel : wheels) {
      if (wheel.load == 0) {
        continue;
      }
      double[] n = wheel.normal;
      forceX += wheel.load * n[0];
      forceY += wheel.load * n[1];
      forceZ += wheel.load * n[2];
      yawTorque += wheel.load * yawLever(wheel.arm, n);
    }
    double turn = yawTorque * inverseYawInertia * dt;
    double[] free = freeVelocity;
    for (int row = 0; row < rows.count; row++) {
      double[] d = rows.direction[row];
      double[] v = pointVelocity(wheels[rows.wheel[row]].arm);
      free[row] =
          (v[0] + forceX / mass * dt) * d[0]
              + (v[1] + forceY / mass * dt) * d[1]
              + (v[2] + forceZ / mass * dt) * d[2]
              + turn * rows.yawLever[row];
    }
    return free;
  }

  // How hard a unit force along d at the end of arm turns the chassis about its own up. The tyres
  // see it turn about nothing else: the wheels' loads hold it against pitch and roll far more
  // stiffly than one sub-step shows, and a solve that let it roll would cancel a slide by tipping
  // the chassis instead.
  private double yawLever(double[] arm, double[] d) {
    return rot[2] * (arm[1] * d[2] - arm[2] * d[1])
        + rot[5] * (arm[2] * d[0] - arm[0] * d[2])
        + rot[8] * (arm[0] * d[1] - arm[1] * d[0]);
  }

  // The tyre forces as rows of a small contact problem. A stop row is a force, within its bounds,
  // that would bring its direction's velocity to zero by the end of the sub-step; a fixed row is a
  // force already decided. Solved by projected Gauss-Seidel over the chassis's whole inverse mass.
  private final class Rows {
    private static final int MAX = 2 * MODULES;
    final int[] wheel = new int[MAX];
    final boolean[] isAcross = new boolean[MAX];
    final double[][] direction = new double[MAX][];
    final double[] yawLever = new double[MAX];
    final double[] low = new double[MAX];
    final double[] high = new double[MAX];
    final boolean[] fixed = new boolean[MAX];
    final double[] force = new double[MAX];
    // Velocity along row a per unit force along row b, per second.
    final double[][] response = new double[MAX][MAX];
    int count;

    void clear() {
      count = 0;
      Arrays.fill(fixed, false);
      Arrays.fill(force, 0);
    }

    void given(int i, boolean across, double value) {
      int row = add(i, across);
      fixed[row] = true;
      force[row] = value;
    }

    void stop(int i, boolean across, double low, double high) {
      int row = add(i, across);
      this.low[row] = low;
      this.high[row] = high;
    }

    void fix(int row, double value) {
      fixed[row] = true;
      force[row] = value;
    }

    int rowOf(int i, boolean across) {
      for (int row = 0; row < count; row++) {
        if (wheel[row] == i && isAcross[row] == across) {
          return row;
        }
      }
      throw new IllegalArgumentException("no row for module " + i);
    }

    private int add(int i, boolean across) {
      int row = count++;
      wheel[row] = i;
      isAcross[row] = across;
      direction[row] = across ? wheels[i].across : wheels[i].along;
      yawLever[row] = yawLever(wheels[i].arm, direction[row]);
      return row;
    }

    void solve(double[] free, double dt) {
      buildResponse();
      for (int row = 0; row < count; row++) {
        if (!fixed[row]) {
          force[row] = Math.clamp(0, low[row], high[row]);
        }
      }
      for (int iteration = 0; iteration < SOLVER_ITERATIONS; iteration++) {
        for (int row = 0; row < count; row++) {
          if (fixed[row]) {
            continue;
          }
          double give = TYRE_GIVE / mass * staticLoad / Math.max(wheels[wheel[row]].load, STOPPED);
          double velocity = free[row] + give * force[row] * dt;
          for (int other = 0; other < count; other++) {
            velocity += response[row][other] * force[other] * dt;
          }
          double correction = -velocity / ((response[row][row] + give) * dt);
          force[row] = Math.clamp(force[row] + correction, low[row], high[row]);
        }
      }
    }

    private void buildResponse() {
      for (int a = 0; a < count; a++) {
        for (int b = 0; b < count; b++) {
          response[a][b] =
              dot(direction[a], direction[b]) / mass
                  + yawLever[a] * yawLever[b] * inverseYawInertia;
        }
      }
    }
  }

  // A constant torque against the wheel's rotation. At a standstill it holds against the motor up
  // to its own size and no further.
  private double rollingResistanceOn(int i, double motorTorque) {
    return Math.abs(wheelSpeed[i]) > STOPPED
        ? Math.copySign(rollingResistance, wheelSpeed[i])
        : Math.clamp(motorTorque, -rollingResistance, rollingResistance);
  }

  // The force that would bring a slipping wheel's tread back to the ground's speed within this
  // sub-step. Inside the friction circle, the wheel grips again.
  private double slippingDemand(int i, double axleTorque, double groundAlong, double dt) {
    double slipSpeed = wheelSpeed[i] * wheelRadius - groundAlong;
    return axleTorque / wheelRadius + driveInertia / (wheelRadius * wheelRadius) * slipSpeed / dt;
  }

  // A sliding tyre's force opposes its slip velocity, and never by more than was demanded. Scaling
  // the along and across demands back in proportion instead weighs the wheel's own slip against
  // the chassis, and a wheel sliding sideways then spins free of the ground.
  private double slidingForceAlong(int i, double demand, double maxGrip) {
    var wheel = wheels[i];
    double slipAlong = wheelSpeed[i] * wheelRadius - wheel.groundAlong;
    double slip = Math.hypot(slipAlong, wheel.groundAcross);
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

  // Body frame to field frame, rotation only.
  private double rx(double x, double y, double z) {
    return rot[0] * x + rot[1] * y + rot[2] * z;
  }

  private double ry(double x, double y, double z) {
    return rot[3] * x + rot[4] * y + rot[5] * z;
  }

  private double rz(double x, double y, double z) {
    return rot[6] * x + rot[7] * y + rot[8] * z;
  }

  private static double dot(double[] a, double[] b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  private static void setUnit(double[] out, double x, double y, double z) {
    double length = Math.sqrt(x * x + y * y + z * z);
    out[0] = x / length;
    out[1] = y / length;
    out[2] = z / length;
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
    for (int i = 0; i < MODULES; i++) {
      supplyCurrents[i] =
          supplyCurrent(driveMotor, driveCurrentLimit, driveVolts[i], driveMotorSpeed(i), rail);
      supplyCurrents[MODULES + i] =
          supplyCurrent(steerMotor, steerCurrentLimit, steerVolts[i], steerMotorSpeed(i), rail);
    }
    return supplyCurrents;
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
