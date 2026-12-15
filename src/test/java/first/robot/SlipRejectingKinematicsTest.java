// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

class SlipRejectingKinematicsTest {
  private static final int MODULES = 4;
  private static final double PERIOD = Constants.LOOP_PERIOD.in(Seconds);
  private static final double TOLERANCE = 1e-9;
  private static final int FRONT_LEFT = 0;
  private static final int FRONT_RIGHT = 1;

  private final SwerveDriveKinematics wpilib =
      new SwerveDriveKinematics(DriveConstants.simConfig().moduleLocations());
  private final SlipRejectingKinematics kinematics = new SlipRejectingKinematics(wpilib, true);
  private final ChassisVelocities motion = new ChassisVelocities(1.2, -0.7, 2.0);

  private SwerveModulePosition[] positions = {
    new SwerveModulePosition(0.3, Rotation2d.fromDegrees(10)),
    new SwerveModulePosition(-1.1, Rotation2d.fromDegrees(-80)),
    new SwerveModulePosition(2.0, Rotation2d.fromDegrees(170)),
    new SwerveModulePosition(0.0, Rotation2d.fromDegrees(45))
  };

  @Test
  void aRigidBodyIsNotFlaggedAndGivesWpilibsTwist() {
    for (int cycle = 0; cycle < 10; cycle++) {
      var next = advance(positions, new double[MODULES]);
      var expected = wpilib.toTwist2d(positions, next);

      var twist = cycle(next);

      assertTwist(expected, twist);
      assertArrayEquals(new boolean[MODULES], kinematics.slipDetected(), "cycle " + cycle);
      assertEquals(4, kinematics.modulesUsed());
      for (double residual : kinematics.residuals()) {
        assertEquals(0, residual, 1e-6);
      }
    }
  }

  @Test
  void aWheelRunningAheadOfTheOthersIsFlaggedAndLeftOutOfTheTwist() {
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 1.0;

    cycle(advance(positions, slip));
    var twist = cycle(advance(positions, slip));

    assertArrayEquals(new boolean[] {false, true, false, false}, kinematics.slipDetected());
    assertEquals(3, kinematics.modulesUsed());
    assertTwist(rigidTwist(), twist);
    assertEquals(1.0, kinematics.residuals()[FRONT_RIGHT], 1e-6);
  }

  @Test
  void oneCycleOfDisagreementIsNotYetSlip() {
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 1.0;

    cycle(advance(positions, slip));

    assertArrayEquals(new boolean[MODULES], kinematics.slipDetected());
    assertEquals(4, kinematics.modulesUsed());
  }

  @Test
  void theFlagIsHeldForAFewCyclesAfterTheWheelAgrees() {
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 1.0;
    cycle(advance(positions, slip));
    cycle(advance(positions, slip));

    for (int held = 0; held < DriveConstants.SLIP_HOLD_CYCLES; held++) {
      cycle(advance(positions, new double[MODULES]));
      assertEquals(3, kinematics.modulesUsed(), "released after " + held + " cycles");
    }
    cycle(advance(positions, new double[MODULES]));

    assertArrayEquals(new boolean[MODULES], kinematics.slipDetected());
    assertEquals(4, kinematics.modulesUsed());
  }

  // Both front wheels spin up together, so the four split two against two. The pair that kept
  // the chassis's last motion is the one believed.
  @Test
  void bothWheelsOnOneAxleSpinningUpAreFlaggedTogether() {
    for (int cycle = 0; cycle < 3; cycle++) {
      cycle(advance(positions, new double[MODULES]));
    }
    var slip = new double[MODULES];
    slip[FRONT_LEFT] = 1.5;
    slip[FRONT_RIGHT] = 1.5;

    cycle(advance(positions, slip));
    var twist = cycle(advance(positions, slip));

    assertArrayEquals(new boolean[] {true, true, false, false}, kinematics.slipDetected());
    assertEquals(2, kinematics.modulesUsed());
    assertTwist(rigidTwist(), twist);
  }

  // A loop that overran is a longer cycle, not a faster wheel.
  @Test
  void anOverrunCycleReportsTheResidualInMetresPerSecond() {
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 1.0;

    cycle(advance(positions, slip, 2 * PERIOD), 2 * PERIOD);

    assertEquals(1.0, kinematics.residuals()[FRONT_RIGHT], 1e-6);
  }

  @Test
  void aWheelUnderTheLimitOverOverrunCyclesIsNotFlagged() {
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 0.08;

    cycle(advance(positions, slip, 2 * PERIOD), 2 * PERIOD);
    cycle(advance(positions, slip, 2 * PERIOD), 2 * PERIOD);

    assertArrayEquals(new boolean[MODULES], kinematics.slipDetected());
    assertEquals(4, kinematics.modulesUsed());
  }

  @Test
  void turnedOffItFlagsButStillGivesWpilibsTwist() {
    var plain = new SlipRejectingKinematics(wpilib, false);
    var slip = new double[MODULES];
    slip[FRONT_RIGHT] = 1.0;
    plain.startCycle(motion.omega * PERIOD, PERIOD);
    var first = advance(positions, slip);
    plain.toTwist2d(positions, first);
    plain.startCycle(motion.omega * PERIOD, PERIOD);
    var second = advance(first, slip);

    var twist = plain.toTwist2d(first, second);

    assertTwist(wpilib.toTwist2d(first, second), twist);
    assertArrayEquals(new boolean[] {false, true, false, false}, plain.slipDetected());
    assertEquals(4, plain.modulesUsed());
  }

  private Twist2d cycle(SwerveModulePosition[] next) {
    return cycle(next, PERIOD);
  }

  private Twist2d cycle(SwerveModulePosition[] next, double seconds) {
    kinematics.startCycle(motion.omega * seconds, seconds);
    var twist = kinematics.toTwist2d(positions, next);
    positions = next;
    return twist;
  }

  // Each wheel moves as the rigid chassis says, plus its own slip along the wheel in m/s.
  private SwerveModulePosition[] advance(SwerveModulePosition[] from, double[] slip) {
    return advance(from, slip, PERIOD);
  }

  private SwerveModulePosition[] advance(
      SwerveModulePosition[] from, double[] slip, double seconds) {
    var velocities = wpilib.toSwerveModuleVelocities(motion);
    var next = new SwerveModulePosition[MODULES];
    for (int i = 0; i < MODULES; i++) {
      next[i] =
          new SwerveModulePosition(
              from[i].distance + (velocities[i].velocity + slip[i]) * seconds, velocities[i].angle);
    }
    return next;
  }

  private Twist2d rigidTwist() {
    return new Twist2d(motion.vx * PERIOD, motion.vy * PERIOD, motion.omega * PERIOD);
  }

  private static void assertTwist(Twist2d expected, Twist2d actual) {
    assertEquals(expected.dx, actual.dx, TOLERANCE, "dx");
    assertEquals(expected.dy, actual.dy, TOLERANCE, "dy");
    assertEquals(expected.dtheta, actual.dtheta, TOLERANCE, "dtheta");
  }
}
