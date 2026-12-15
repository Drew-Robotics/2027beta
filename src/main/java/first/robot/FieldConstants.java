// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Meters;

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
import org.wpilib.units.measure.Distance;

public final class FieldConstants {
  public static final TunableBoolean MIRRORED = Tunables.addBoolean("Mirrored", false);

  // Choreo's field, wall to wall. The 2027 field is unannounced.
  public static final Distance FIELD_LENGTH = Meters.of(16.541);
  public static final Distance FIELD_WIDTH = Meters.of(8.0692);

  // Under the deploy directory. Written by tools/field-collision from FIRST's field model; the
  // 2027 field is unannounced, so this is 2026's.
  public static final String COLLISION_MODEL = "field/2026-rebuilt-collision.json";

  // WPILib's field frame is centred with +X toward the blue wall. Choreo still draws from the blue
  // wall's right corner with +X toward red, which in WPILib's frame is this pose (Field.setOrigin,
  // BLUE_ALLIANCE_WALL_RIGHT_SIDE).
  private static final Pose2d CHOREO_ORIGIN =
      new Pose2d(FIELD_LENGTH.div(2), FIELD_WIDTH.div(2), Rotation2d.PI);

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

  // Wheel forces are robot-relative, so the flip leaves them alone and the mirror does not.
  public static PlannedPath forCurrentAlliance(PlannedPath path) {
    return new PlannedPath(forCurrentAlliance(path.trajectory()), path.forces());
  }

  public static HolonomicTrajectory withDashboardMirror(HolonomicTrajectory trajectory) {
    return MIRRORED.getAsBoolean() ? mirror(trajectory) : trajectory;
  }

  public static PlannedPath withDashboardMirror(PlannedPath path) {
    return MIRRORED.getAsBoolean() ? mirror(path) : path;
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

  public static PlannedPath mirror(PlannedPath path) {
    return new PlannedPath(mirror(path.trajectory()), path.forces().mirrored());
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

  // +X is the blue wall, so a blue driver's back is to +X and a red driver's to -X.
  public static Rotation2d facingAwayFromDriver(boolean onRed) {
    return onRed ? Rotation2d.ZERO : Rotation2d.PI;
  }

  // Default to blue until the Driver Station reports an alliance.
  public static boolean onRed() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }
}
