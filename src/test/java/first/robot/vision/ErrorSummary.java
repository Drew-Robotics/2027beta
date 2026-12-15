// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.util.Arrays;
import org.wpilib.math.geometry.Pose3d;

// How far an estimate strayed from the true pose over a run, in the units it was handed.
record ErrorSummary(int samples, double median, double p95, double max) {
  static ErrorSummary of(double... errors) {
    if (errors.length == 0) {
      throw new IllegalArgumentException("no samples");
    }
    var sorted = errors.clone();
    Arrays.sort(sorted);
    return new ErrorSummary(
        sorted.length,
        percentile(sorted, 0.5),
        percentile(sorted, 0.95),
        sorted[sorted.length - 1]);
  }

  // Nearest rank, so every figure is an error that actually happened.
  private static double percentile(double[] sorted, double fraction) {
    int rank = (int) Math.ceil(fraction * sorted.length);
    return sorted[Math.max(rank, 1) - 1];
  }

  // On the floor: height is not what a driver or a path follower sees.
  static double translationError(Pose3d estimate, Pose3d truth) {
    return estimate.toPose2d().getTranslation().getDistance(truth.toPose2d().getTranslation());
  }

  @Override
  public String toString() {
    return String.format(
        "median %.1f cm, p95 %.1f cm, max %.1f cm over %d samples",
        median * 100, p95 * 100, max * 100, samples);
  }
}
