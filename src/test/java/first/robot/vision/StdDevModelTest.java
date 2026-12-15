// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;

class StdDevModelTest {
  private static final StdDevModel MODEL = new StdDevModel(0.01, 0.03);
  private static final int X = 0;
  private static final int Y = 1;
  private static final int Z = 2;
  private static final int THETA = 3;

  @Test
  void twoTagsAtTwoMetresGiveTheCoefficientsThemselves() {
    var stdDevs = MODEL.stdDevs(2.0, 2, 1.0);

    assertEquals(0.01, stdDevs.get(X, 0), 1e-12);
    assertEquals(0.01, stdDevs.get(Y, 0), 1e-12);
    assertEquals(0.01, stdDevs.get(Z, 0), 1e-12);
    assertEquals(0.03, stdDevs.get(THETA, 0), 1e-12);
  }

  @Test
  void deviationsRiseWithTheSquareOfDistance() {
    var near = MODEL.stdDevs(1.0, 2, 1.0);
    var far = MODEL.stdDevs(3.0, 2, 1.0);

    for (int axis = 0; axis < 4; axis++) {
      assertEquals(9.0, far.get(axis, 0) / near.get(axis, 0), 1e-9);
    }
  }

  @Test
  void deviationsFallWithTheSquareOfTagCount() {
    var two = MODEL.stdDevs(3.0, 2, 1.0);
    var four = MODEL.stdDevs(3.0, 4, 1.0);

    for (int axis = 0; axis < 4; axis++) {
      assertEquals(0.25, four.get(axis, 0) / two.get(axis, 0), 1e-9);
    }
  }

  @Test
  void aCameraFactorScalesEveryAxis() {
    var plain = MODEL.stdDevs(3.0, 2, 1.0);
    var doubled = MODEL.stdDevs(3.0, 2, 2.0);

    for (int axis = 0; axis < 4; axis++) {
      assertEquals(2.0, doubled.get(axis, 0) / plain.get(axis, 0), 1e-9);
    }
  }

  @Test
  void aSingleTagCorrectsTranslationOnlyAndLeavesHeightAndRotationToTheGyro() {
    var stdDevs = MODEL.stdDevs(1.0, 1, 1.0);

    assertEquals(0.01, stdDevs.get(X, 0), 1e-12);
    assertEquals(0.01, stdDevs.get(Y, 0), 1e-12);
    assertEquals(Double.POSITIVE_INFINITY, stdDevs.get(Z, 0));
    assertEquals(Double.POSITIVE_INFINITY, stdDevs.get(THETA, 0));
  }

  @Test
  void multiTagFramesAreFiniteOnEveryAxis() {
    Matrix<N4, N1> stdDevs = MODEL.stdDevs(6.0, 2, 1.5);

    for (int axis = 0; axis < 4; axis++) {
      assertTrue(Double.isFinite(stdDevs.get(axis, 0)), "axis " + axis);
    }
  }
}
