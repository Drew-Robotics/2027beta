// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.stream.IntStream;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class ErrorSummaryTest {
  @Test
  void oneHundredErrorsOfOneToOneHundred() {
    var summary = ErrorSummary.of(IntStream.rangeClosed(1, 100).asDoubleStream().toArray());

    assertEquals(100, summary.samples());
    assertEquals(50, summary.median());
    assertEquals(95, summary.p95());
    assertEquals(100, summary.max());
  }

  @Test
  void aSingleErrorIsEveryFigure() {
    var summary = ErrorSummary.of(0.3);

    assertEquals(0.3, summary.median());
    assertEquals(0.3, summary.p95());
    assertEquals(0.3, summary.max());
  }

  @Test
  void noErrorsIsNotASummary() {
    assertThrows(IllegalArgumentException.class, ErrorSummary::of);
  }

  @Test
  void translationErrorIgnoresHeightAndRotation() {
    var truth = new Pose3d(1, 2, 0, Rotation3d.ZERO);
    var estimate = new Pose3d(4, 6, 0.5, new Rotation3d(0, 0, 1));

    assertEquals(5, ErrorSummary.translationError(estimate, truth), 1e-12);
  }
}
