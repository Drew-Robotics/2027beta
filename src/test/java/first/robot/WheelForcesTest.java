// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class WheelForcesTest {
  private static final double EPSILON = 1e-9;
  private static final int FRONT_LEFT = 0;
  private static final int FRONT_RIGHT = 1;
  private static final int BACK_LEFT = 2;
  private static final int BACK_RIGHT = 3;

  private final WheelForces forces =
      new WheelForces(
          new double[] {0, 1},
          new Translation2d[][] {
            {force(1, 10), force(2, 20), force(3, 30), force(4, 40)},
            {force(3, 30), force(4, 40), force(5, 50), force(6, 60)}
          });

  @Test
  void aTimeBetweenSamplesIsInterpolated() {
    assertEquals(1.5, forces.at(0.25, FRONT_LEFT).getX(), EPSILON);
    assertEquals(15, forces.at(0.25, FRONT_LEFT).getY(), EPSILON);
  }

  // The follower's clock runs on past the last sample while it waits for the robot to arrive.
  @Test
  void aTimeOutsideThePathHoldsTheNearestSample() {
    assertEquals(1, forces.at(-1, FRONT_LEFT).getX(), EPSILON);
    assertEquals(6, forces.at(5, BACK_RIGHT).getX(), EPSILON);
  }

  // Reflected across the field's long axis, the robot's left side is doing what its right side
  // was, and every sideways push points the other way.
  @Test
  void aMirrorSwapsLeftWithRightAndReversesSidewaysForce() {
    var mirrored = forces.mirrored();

    assertEquals(2, mirrored.at(0, FRONT_LEFT).getX(), EPSILON);
    assertEquals(-20, mirrored.at(0, FRONT_LEFT).getY(), EPSILON);
    assertEquals(1, mirrored.at(0, FRONT_RIGHT).getX(), EPSILON);
    assertEquals(4, mirrored.at(0, BACK_LEFT).getX(), EPSILON);
    assertEquals(-30, mirrored.at(0, BACK_RIGHT).getY(), EPSILON);
  }

  @Test
  void aSampleWithoutFourWheelsIsRejected() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new WheelForces(
                new double[] {0, 1}, new Translation2d[][] {{force(1, 1)}, {force(1, 1)}}));
  }

  private static Translation2d force(double forward, double left) {
    return new Translation2d(forward, left);
  }
}
