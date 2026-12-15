// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;

public record SwerveSimConfig(
    Translation2d frontLeft,
    Translation2d frontRight,
    Translation2d backLeft,
    Translation2d backRight,
    Distance wheelRadius,
    // Tread, across the wheel.
    Distance wheelWidth,
    Axis drive,
    Axis steer,
    Mass mass,
    // About the vertical axis through the centre of mass.
    MomentOfInertia inertia,
    // Tyre on carpet.
    double wheelFriction,
    Chassis chassis,
    CollisionModel field) {

  // Inertia is everything the motor turns and friction is a constant torque against the motion,
  // both at the output: the wheel for drive, the module for steer.
  public record Axis(
      DCMotor motor,
      double reduction,
      MomentOfInertia inertia,
      Current currentLimit,
      Torque friction) {}

  // The frame is the robot perimeter, bumpers excluded, from the belly pan up to the robot's top;
  // the bumpers are a band of constant thickness around it. Heights are above flat floor.
  public record Chassis(
      Distance frameLength,
      Distance frameWidth,
      Distance frameClearance,
      Distance bumperThickness,
      Distance bumperBottom,
      Distance bumperHeight,
      Distance height,
      Distance centreOfMassHeight,
      MomentOfInertia rollInertia,
      MomentOfInertia pitchInertia) {

    public Distance bumperLength() {
      return frameLength.plus(bumperThickness.times(2));
    }

    public Distance bumperWidth() {
      return frameWidth.plus(bumperThickness.times(2));
    }

    public Chassis withHeight(Distance height) {
      return new Chassis(
          frameLength,
          frameWidth,
          frameClearance,
          bumperThickness,
          bumperBottom,
          bumperHeight,
          height,
          centreOfMassHeight,
          rollInertia,
          pitchInertia);
    }

    public Chassis withCentreOfMassHeight(Distance centreOfMassHeight) {
      return new Chassis(
          frameLength,
          frameWidth,
          frameClearance,
          bumperThickness,
          bumperBottom,
          bumperHeight,
          height,
          centreOfMassHeight,
          rollInertia,
          pitchInertia);
    }
  }

  public SwerveSimConfig withField(CollisionModel field) {
    return new SwerveSimConfig(
        frontLeft,
        frontRight,
        backLeft,
        backRight,
        wheelRadius,
        wheelWidth,
        drive,
        steer,
        mass,
        inertia,
        wheelFriction,
        chassis,
        field);
  }

  public SwerveSimConfig withChassis(Chassis chassis) {
    return new SwerveSimConfig(
        frontLeft,
        frontRight,
        backLeft,
        backRight,
        wheelRadius,
        wheelWidth,
        drive,
        steer,
        mass,
        inertia,
        wheelFriction,
        chassis,
        field);
  }

  // The order every array in this package is indexed by.
  public Translation2d[] moduleLocations() {
    return new Translation2d[] {frontLeft, frontRight, backLeft, backRight};
  }
}
