// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import java.util.Optional;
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
    Axis drive,
    Axis steer,
    Mass mass,
    MomentOfInertia inertia,
    // Tyre on carpet.
    double wheelFriction,
    // Empty is free space.
    Optional<Boundary> boundary) {

  // Inertia is everything the motor turns and friction is a constant torque against the motion,
  // both at the output: the wheel for drive, the module for steer.
  public record Axis(
      DCMotor motor,
      double reduction,
      MomentOfInertia inertia,
      Current currentLimit,
      Torque friction) {}

  // A field centred on the origin, and the chassis rectangle that meets its walls.
  public record Boundary(
      Distance fieldLength, Distance fieldWidth, Distance bumperLength, Distance bumperWidth) {}

  public SwerveSimConfig withBoundary(Boundary boundary) {
    return new SwerveSimConfig(
        frontLeft,
        frontRight,
        backLeft,
        backRight,
        wheelRadius,
        drive,
        steer,
        mass,
        inertia,
        wheelFriction,
        Optional.of(boundary));
  }

  // The order every array in this package is indexed by.
  public Translation2d[] moduleLocations() {
    return new Translation2d[] {frontLeft, frontRight, backLeft, backRight};
  }
}
