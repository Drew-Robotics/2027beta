// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.DriveConstants;
import first.robot.sim.SwerveDriveSim;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

class OpenLoopDriveTest {
  private static final int MODULES = 4;
  private static final double MAX = DriveConstants.MAX_VELOCITY.in(MetersPerSecond);

  // Rolling resistance costs a fixed speed rather than a share of it, so without kS a small stick
  // loses most of what it asks for while a half stick barely notices.
  @Test
  void aSmallStickGetsTheSameShareOfItsSpeedAsAHalfStick() {
    double small = MAX * 0.02;
    double half = MAX / 2;

    assertEquals(
        settledSpeed(half) / half,
        settledSpeed(small) / small,
        0.03,
        "the stick loses a fixed speed rather than a share of it");
  }

  @Test
  void theStaticTermPushesTheWayTheWheelIsAskedToTurnAndStopsAtRest() {
    double kS = DriveConstants.gains().drive().kS();
    double kV = DriveConstants.gains().drive().kV();

    assertEquals(kS + kV, SwerveModule.openLoopVolts(1), 1e-9);
    assertEquals(-(kS + kV), SwerveModule.openLoopVolts(-1), 1e-9);
    assertEquals(0, SwerveModule.openLoopVolts(0), 1e-9);
  }

  private static double settledSpeed(double asked) {
    var sim = new SwerveDriveSim(DriveConstants.simConfig());
    double[] driveVolts = new double[MODULES];
    double[] steerVolts = new double[MODULES];
    Arrays.fill(driveVolts, SwerveModule.openLoopVolts(asked));

    double dt = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
    for (int step = 0; step < Math.round(3 / dt); step++) {
      sim.update(driveVolts, steerVolts, dt);
    }
    return sim.trueVelocity().vx;
  }
}
