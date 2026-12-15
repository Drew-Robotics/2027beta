// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import first.robot.DriveConstants;
import org.junit.jupiter.api.Test;

class HeadingHoldTest {
  private static final double DEGREE = Math.toRadians(1);
  private static final double MAX = DriveConstants.HEADING_HOLD_MAX_OMEGA.in(RadiansPerSecond);
  private static final double CLIP = DriveConstants.HEADING_HOLD_CLIP.in(Radians);

  // CCW is positive, so a robot clockwise of its target has to turn CCW to get back.
  @Test
  void aRobotTurnedClockwiseOfItsTargetIsTurnedBackCounterClockwise() {
    assertTrue(HeadingHold.correction(0, -2 * DEGREE, 0) > 0);
    assertTrue(HeadingHold.correction(0, 2 * DEGREE, 0) < 0);
    assertEquals(0, HeadingHold.correction(1, 1, 0), 1e-12);
  }

  // On the measurement, so a robot already swinging back is braked rather than pushed harder.
  @Test
  void aRobotAlreadyTurningBackIsDamped() {
    double still = HeadingHold.correction(0, -2 * DEGREE, 0);
    assertTrue(HeadingHold.correction(0, -2 * DEGREE, 1) < still);
    assertTrue(HeadingHold.correction(0, 0, 1) < 0);
  }

  @Test
  void theShortWayRoundIsTakenAcrossTheHalfTurn() {
    double justCcwOfHalfTurn = Math.PI - DEGREE;
    double justCwOfHalfTurn = -Math.PI + DEGREE;

    // Two degrees apart across +-180, not 358: a small CW turn gets there.
    double omega = HeadingHold.correction(justCwOfHalfTurn, justCcwOfHalfTurn, 0);
    assertTrue(omega > 0, "turned the long way: " + omega);
    assertEquals(DriveConstants.HEADING_HOLD_KP * 2 * DEGREE, omega, 1e-9);
  }

  @Test
  void theCorrectionNeverExceedsItsClamp() {
    assertEquals(MAX, HeadingHold.correction(Math.PI / 2, 0, 0), 1e-12);
    assertEquals(-MAX, HeadingHold.correction(-Math.PI / 2, 0, 0), 1e-12);
    assertEquals(MAX, HeadingHold.correction(0, 0, -1000), 1e-12);
    assertTrue(
        MAX < DriveConstants.DRIVER_MAX_ANGULAR_VELOCITY.in(RadiansPerSecond) / 2,
        "the hold can turn the robot nearly as fast as the driver can");
  }

  // A shove that turns the robot further than the clip drags the target with it.
  @Test
  void aTargetFurtherThanTheClipIsDraggedToItsEdge() {
    assertEquals(0.5 - CLIP, HeadingHold.clip(0, 0.5), 1e-12);
    assertEquals(-0.5 + CLIP, HeadingHold.clip(0, -0.5), 1e-12);
    assertEquals(0.02, HeadingHold.clip(0.02, 0), 1e-12);
  }

  @Test
  void theClipMeasuresTheShortWayRound() {
    double target = Math.PI - DEGREE;
    double yaw = -Math.PI + DEGREE;

    assertEquals(target, HeadingHold.clip(target, yaw), 1e-12);
  }

  @Test
  void aStillRobotIsCapturedAtOnce() {
    var hold = new HeadingHold();

    hold.update(0.3, 0, true, false, 0);

    assertTrue(hold.isActive());
    assertEquals(0.3, hold.target(), 1e-12);
  }

  // A robot still coasting out of a spin is let go until it slows below the capture rate, so the
  // hold does not haul it back to where the stick was released.
  @Test
  void aRobotStillTurningIsCapturedOnceItSlows() {
    var hold = new HeadingHold();
    double fast = Math.toRadians(30);
    double slow = Math.toRadians(9);

    assertEquals(0, hold.update(0.0, fast, true, false, 0.00));
    assertEquals(0, hold.update(0.1, fast, true, false, 0.10));
    assertFalse(hold.isActive());
    hold.update(0.2, slow, true, false, 0.15);

    assertTrue(hold.isActive());
    assertEquals(0.2, hold.target(), 1e-12);
  }

  @Test
  void aRobotThatNeverSlowsIsCapturedAfterAQuarterSecond() {
    var hold = new HeadingHold();
    double fast = Math.toRadians(30);

    hold.update(0.0, fast, true, false, 1.00);
    hold.update(0.1, fast, true, false, 1.24);
    assertFalse(hold.isActive());
    hold.update(0.2, fast, true, false, 1.25);

    assertTrue(hold.isActive());
    assertEquals(0.2, hold.target(), 1e-12);
  }

  @Test
  void theRightStickClearsTheTarget() {
    var hold = new HeadingHold();
    hold.update(0.3, 0, true, false, 0);

    assertEquals(0, hold.update(0.3, 0, true, true, 0.01));
    assertFalse(hold.isActive());

    // And the wait starts again from the second release, not the first.
    double fast = Math.toRadians(30);
    hold.update(0.5, fast, true, false, 0.30);
    assertFalse(hold.isActive(), "captured at once from a quarter second after the first release");
  }

  // A small omega with no translation steers all four modules, so a stopped robot is not held.
  @Test
  void noTranslationClearsTheTargetAndAsksForNothing() {
    var hold = new HeadingHold();
    hold.update(0.3, 0, true, false, 0);

    assertEquals(0, hold.update(0.5, 0, false, false, 0.01));
    assertFalse(hold.isActive());
  }

  @Test
  void aHeldTargetIsDraggedByAShoveAndPullsTheRobotBack() {
    var hold = new HeadingHold();
    hold.update(0, 0, true, false, 0);

    double omega = hold.update(0.5, 0, true, false, 0.01);

    assertEquals(0.5 - CLIP, hold.target(), 1e-12);
    assertEquals(-DriveConstants.HEADING_HOLD_KP * CLIP, omega, 1e-12);
    assertTrue(omega < 0);
  }
}
