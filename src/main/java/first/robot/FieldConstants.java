// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

public final class FieldConstants {
  public static final TunableBoolean MIRRORED = Tunables.addBoolean("Mirrored", false);

  // WPILib's field frame is centred with +X toward the blue wall. Choreo still draws from the blue
  // wall's right corner with +X toward red, which in WPILib's frame is this pose (Field.setOrigin,
  // BLUE_ALLIANCE_WALL_RIGHT_SIDE). Choreo's field is 16.541 x 8.0692 m.
  private static final Pose2d CHOREO_ORIGIN = new Pose2d(16.541 / 2, 8.0692 / 2, Rotation2d.PI);

  // Before anything seeds it, the robot assumes it was switched on at field centre facing the red
  // wall, so the gyro's zero is a field heading of a half turn.
  public static final Pose2d BOOT_POSE = new Pose2d(0, 0, Rotation2d.PI);

  private FieldConstants() {}

  public static Pose2d fromChoreo(Pose2d choreo) {
    return CHOREO_ORIGIN.plus(new Transform2d(choreo.getTranslation(), choreo.getRotation()));
  }

  public static HolonomicSample fromChoreo(HolonomicSample choreo) {
    var turn = CHOREO_ORIGIN.getRotation();
    return new HolonomicSample(
        choreo.time,
        fromChoreo(choreo.pose),
        choreo.velocity.toFieldRelative(turn),
        choreo.acceleration.toFieldRelative(turn));
  }

  public static Pose2d toChoreo(Pose2d field) {
    return field.relativeTo(CHOREO_ORIGIN);
  }

  public static HolonomicTrajectory forCurrentAlliance(HolonomicTrajectory trajectory) {
    return onRed() ? flip(trajectory) : trajectory;
  }

  public static HolonomicTrajectory withDashboardMirror(HolonomicTrajectory trajectory) {
    return MIRRORED.getAsBoolean() ? mirror(trajectory) : trajectory;
  }

  // Convert a measured pose back to the path's frame before comparing it to path thresholds.
  public static Pose2d toAuthoredPathFrame(Pose2d pose) {
    var flipped = onRed() ? flip(pose) : pose;
    return MIRRORED.getAsBoolean() ? mirror(flipped) : flipped;
  }

  // With a center origin, an alliance flip is a 180-degree rotation.
  public static HolonomicTrajectory flip(HolonomicTrajectory trajectory) {
    return new HolonomicTrajectory(
        trajectory.getSamples().stream().map(FieldConstants::flip).toList());
  }

  // Not HolonomicTrajectory.transformBy, which applies its transform in the first sample's frame
  // rather than about the field's origin.
  private static HolonomicSample flip(HolonomicSample sample) {
    return new HolonomicSample(
        sample.time,
        flip(sample.pose),
        new ChassisVelocities(-sample.velocity.vx, -sample.velocity.vy, sample.velocity.omega),
        new ChassisAccelerations(
            -sample.acceleration.ax, -sample.acceleration.ay, sample.acceleration.alpha));
  }

  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(-pose.getX(), -pose.getY(), pose.getRotation().rotateBy(Rotation2d.PI));
  }

  // Reflect across the field's long axis (y = 0).
  public static HolonomicTrajectory mirror(HolonomicTrajectory trajectory) {
    return new HolonomicTrajectory(
        trajectory.getSamples().stream().map(FieldConstants::mirror).toList());
  }

  private static HolonomicSample mirror(HolonomicSample sample) {
    return new HolonomicSample(
        sample.time,
        mirror(sample.pose),
        // A reflection reverses rotation direction.
        new ChassisVelocities(sample.velocity.vx, -sample.velocity.vy, -sample.velocity.omega),
        new ChassisAccelerations(
            sample.acceleration.ax, -sample.acceleration.ay, -sample.acceleration.alpha));
  }

  public static Pose2d mirror(Pose2d pose) {
    return new Pose2d(pose.getX(), -pose.getY(), pose.getRotation().unaryMinus());
  }

  // Default to blue until the Driver Station reports an alliance.
  public static boolean onRed() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }
}
