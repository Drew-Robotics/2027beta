// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

class FieldConstantsTest {
  private static final double TOLERANCE = 1e-9;
  private static final Rotation2d ANGLE = Rotation2d.fromDegrees(30);

  private static final HolonomicTrajectory PATH =
      new HolonomicTrajectory(
          List.of(
              new HolonomicSample(
                  0,
                  new Pose2d(2, 3, Rotation2d.fromDegrees(30)),
                  new ChassisVelocities(1, 2, 0.5),
                  new ChassisAccelerations(3, 4, 0.75)),
              new HolonomicSample(
                  1,
                  new Pose2d(4, 5, Rotation2d.fromDegrees(30)),
                  new ChassisVelocities(1, 2, 0.5),
                  new ChassisAccelerations(3, 4, 0.75))));

  // The toggle is process-wide, so a test that leaves it armed mirrors every path in every test
  // that runs after it.
  @AfterEach
  void disarmTheMirror() {
    FieldConstants.MIRRORED.set(false);
  }

  // The origin is field centre, so the flip is a rotation about it: the translation inverts, the
  // heading turns half a turn, and the two spins keep their sign because a rotation does not
  // mirror. A reflection — which a corner origin would need — inverts omega instead.
  @Test
  void theFlipIsARotationAboutTheOriginRatherThanAReflection() {
    var flipped = FieldConstants.flip(PATH).start();

    assertEquals(-2, flipped.pose.getX(), TOLERANCE);
    assertEquals(-3, flipped.pose.getY(), TOLERANCE);
    assertEquals(-150, flipped.pose.getRotation().getDegrees(), TOLERANCE);
    assertEquals(-1, flipped.velocity.vx, TOLERANCE);
    assertEquals(-2, flipped.velocity.vy, TOLERANCE);
    assertEquals(0.5, flipped.velocity.omega, TOLERANCE);
    assertEquals(-3, flipped.acceleration.ax, TOLERANCE);
    assertEquals(-4, flipped.acceleration.ay, TOLERANCE);
    assertEquals(0.75, flipped.acceleration.alpha, TOLERANCE);
  }

  // WPILib's own definition: Field.setOrigin(BLUE_ALLIANCE_WALL_RIGHT_SIDE) puts the old
  // blue-corner origin at (length / 2, width / 2) facing a half turn, because +X is toward blue.
  @Test
  void choreosOriginIsTheBlueWallsRightCornerFacingIntoTheField() {
    var origin = FieldConstants.fromChoreo(Pose2d.ZERO);

    assertEquals(16.541 / 2, origin.getX(), TOLERANCE);
    assertEquals(8.0692 / 2, origin.getY(), TOLERANCE);
    assertEquals(180, Math.abs(origin.getRotation().getDegrees()), TOLERANCE);
  }

  // Choreo's far corner is the red wall's left side, which WPILib puts at -X, -Y.
  @Test
  void choreosFarCornerIsOnTheRedHalfOfTheField() {
    var far = FieldConstants.fromChoreo(new Pose2d(16.541, 8.0692, Rotation2d.ZERO));

    assertEquals(-16.541 / 2, far.getX(), TOLERANCE);
    assertEquals(-8.0692 / 2, far.getY(), TOLERANCE);
  }

  // A robot drawn near the blue wall facing the red wall is on the +X half facing -X.
  @Test
  void aPoseDrawnNearTheBlueWallIsAtPositiveXFacingRed() {
    var drawn = FieldConstants.fromChoreo(new Pose2d(2, 2, ANGLE));

    assertEquals(16.541 / 2 - 2, drawn.getX(), TOLERANCE);
    assertEquals(8.0692 / 2 - 2, drawn.getY(), TOLERANCE);
    assertEquals(-150, drawn.getRotation().getDegrees(), TOLERANCE);
  }

  // The vectors are in the field frame too, so they turn with it; spin does not.
  @Test
  void aChoreoSampleTurnsItsVectorsWithTheFrame() {
    var converted =
        FieldConstants.fromChoreo(
            new HolonomicSample(
                0,
                new Pose2d(1, 2, Rotation2d.ZERO),
                new ChassisVelocities(1, 2, 0.5),
                new ChassisAccelerations(3, 4, 0.75)));

    assertEquals(-1, converted.velocity.vx, TOLERANCE);
    assertEquals(-2, converted.velocity.vy, TOLERANCE);
    assertEquals(0.5, converted.velocity.omega, TOLERANCE);
    assertEquals(-3, converted.acceleration.ax, TOLERANCE);
    assertEquals(-4, converted.acceleration.ay, TOLERANCE);
    assertEquals(0.75, converted.acceleration.alpha, TOLERANCE);
  }

  @Test
  void toChoreoUndoesFromChoreo() {
    var drawn = new Pose2d(3, 1, ANGLE);

    var back = FieldConstants.toChoreo(FieldConstants.fromChoreo(drawn));

    assertEquals(3, back.getX(), TOLERANCE);
    assertEquals(1, back.getY(), TOLERANCE);
    assertEquals(30, back.getRotation().getDegrees(), TOLERANCE);
  }

  // A path drawn for blue, flipped for red, is the same path drawn from the red wall.
  @Test
  void aChoreoPoseFlipsToTheRotationOfItselfAboutTheFieldCentre() {
    var flipped = FieldConstants.flip(FieldConstants.fromChoreo(new Pose2d(2, 2, ANGLE)));

    assertEquals(-(16.541 / 2 - 2), flipped.getX(), TOLERANCE);
    assertEquals(-(8.0692 / 2 - 2), flipped.getY(), TOLERANCE);
    assertEquals(30, flipped.getRotation().getDegrees(), TOLERANCE);
  }

  @Test
  void flippingTwiceIsTheOriginalPath() {
    var round = FieldConstants.flip(FieldConstants.flip(PATH)).start();

    assertEquals(2, round.pose.getX(), TOLERANCE);
    assertEquals(3, round.pose.getY(), TOLERANCE);
    assertEquals(30, round.pose.getRotation().getDegrees(), TOLERANCE);
  }

  // No Driver Station is attached under a unit test, which is the same case as a robot on a bench
  // with nobody plugged in. Saying so out loud is Robot's alliance-unknown alert, which is gated
  // on a Driver Station being attached and so stays silent here.
  @Test
  void aMissingAllianceDefaultsToBlueRatherThanFlippingOnAGuess() {
    assertSame(
        PATH,
        FieldConstants.forCurrentAlliance(PATH),
        "a path was flipped with no alliance to go on");
    assertFalse(FieldConstants.onRed(), "a missing alliance did not default to blue");
  }

  // The mirror is a reflection and the flip is a rotation, so the mirror negates the two spins the
  // flip deliberately leaves alone. A mirror that copies the flip's signs tracks translation
  // perfectly and turns the wrong way, which reads as a tuning problem rather than a sign error.
  @Test
  void theMirrorIsAReflectionAboutTheLongAxisRatherThanARotation() {
    var mirrored = FieldConstants.mirror(PATH).start();

    assertEquals(2, mirrored.pose.getX(), TOLERANCE);
    assertEquals(-3, mirrored.pose.getY(), TOLERANCE);
    assertEquals(-30, mirrored.pose.getRotation().getDegrees(), TOLERANCE);
    assertEquals(1, mirrored.velocity.vx, TOLERANCE);
    assertEquals(-2, mirrored.velocity.vy, TOLERANCE);
    assertEquals(-0.5, mirrored.velocity.omega, TOLERANCE);
    assertEquals(3, mirrored.acceleration.ax, TOLERANCE);
    assertEquals(-4, mirrored.acceleration.ay, TOLERANCE);
    assertEquals(-0.75, mirrored.acceleration.alpha, TOLERANCE);
  }

  // Both transforms are applied at the same instant and nothing sequences them, so the order has
  // to stay something nobody has to know.
  @Test
  void theMirrorAndTheAllianceFlipCommute() {
    var mirrorThenFlip = FieldConstants.flip(FieldConstants.mirror(PATH)).start();
    var flipThenMirror = FieldConstants.mirror(FieldConstants.flip(PATH)).start();

    assertEquals(mirrorThenFlip.pose.getX(), flipThenMirror.pose.getX(), TOLERANCE);
    assertEquals(mirrorThenFlip.pose.getY(), flipThenMirror.pose.getY(), TOLERANCE);
    assertEquals(
        mirrorThenFlip.pose.getRotation().getDegrees(),
        flipThenMirror.pose.getRotation().getDegrees(),
        TOLERANCE);
    assertEquals(mirrorThenFlip.velocity.vx, flipThenMirror.velocity.vx, TOLERANCE);
    assertEquals(mirrorThenFlip.velocity.vy, flipThenMirror.velocity.vy, TOLERANCE);
    assertEquals(mirrorThenFlip.velocity.omega, flipThenMirror.velocity.omega, TOLERANCE);
    assertEquals(mirrorThenFlip.acceleration.ax, flipThenMirror.acceleration.ax, TOLERANCE);
    assertEquals(mirrorThenFlip.acceleration.ay, flipThenMirror.acceleration.ay, TOLERANCE);
    assertEquals(mirrorThenFlip.acceleration.alpha, flipThenMirror.acceleration.alpha, TOLERANCE);
  }

  @Test
  void mirroringTwiceIsTheOriginalPath() {
    var round = FieldConstants.mirror(FieldConstants.mirror(PATH)).start();

    assertEquals(2, round.pose.getX(), TOLERANCE);
    assertEquals(3, round.pose.getY(), TOLERANCE);
    assertEquals(30, round.pose.getRotation().getDegrees(), TOLERANCE);
    assertEquals(0.5, round.velocity.omega, TOLERANCE);
  }

  // The path as drawn is what a robot boots into, so a mirror left on from practice cannot be the
  // state nobody set.
  @Test
  void aPathIsFollowedAsAuthoredUntilTheDashboardSaysOtherwise() {
    assertSame(
        PATH,
        FieldConstants.withDashboardMirror(PATH),
        "a path was mirrored with nothing asking for it");
  }

  // The same threshold problem the flip has: a trigger written against the drawn path is compared
  // against a mirrored estimate and fires on the wrong side of the field, so one call has to undo
  // both transforms.
  @Test
  void asAuthoredUndoesTheMirrorAsWellAsTheFlip() {
    FieldConstants.MIRRORED.set(true);
    var drawn = PATH.start().pose;

    var driven = FieldConstants.withDashboardMirror(PATH).start().pose;
    var back = FieldConstants.toAuthoredPathFrame(driven);

    assertEquals(-3, driven.getY(), TOLERANCE);
    assertEquals(drawn.getX(), back.getX(), TOLERANCE);
    assertEquals(drawn.getY(), back.getY(), TOLERANCE);
    assertEquals(drawn.getRotation().getDegrees(), back.getRotation().getDegrees(), TOLERANCE);
  }

  // What the pose call leans on: it has to undo exactly what the trajectory flip did, or a
  // threshold written against the drawn path is compared against the wrong half of the field on
  // red, and fires at a moment nothing in the log explains.
  @Test
  void thePoseFlipUndoesWhatTheTrajectoryFlipDidToTheSamePose() {
    var drawn = PATH.start().pose;

    var driven = FieldConstants.flip(PATH).start().pose;
    var back = FieldConstants.flip(driven);

    assertEquals(-2, driven.getX(), TOLERANCE);
    assertEquals(-3, driven.getY(), TOLERANCE);
    assertEquals(drawn.getX(), back.getX(), TOLERANCE);
    assertEquals(drawn.getY(), back.getY(), TOLERANCE);
    assertEquals(drawn.getRotation().getDegrees(), back.getRotation().getDegrees(), TOLERANCE);
  }
}
