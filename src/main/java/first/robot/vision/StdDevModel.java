// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;

// Each coefficient is the std dev of a one-tag reading from one metre away: metres for kXy,
// radians for kTheta.
public record StdDevModel(double kXy, double kTheta) {
  // x, y, z in metres, then one slot that gates roll, pitch and yaw together. A single tag leaves
  // height and rotation to the gyro: an infinite std dev gives a gain of exactly zero.
  public Matrix<N4, N1> stdDevs(
      double averageTagDistanceMetres, int tagCount, double cameraFactor) {
    double scale =
        averageTagDistanceMetres * averageTagDistanceMetres / (tagCount * tagCount) * cameraFactor;
    double xy = kXy * scale;
    if (tagCount < 2) {
      return VecBuilder.fill(xy, xy, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
    }
    return VecBuilder.fill(xy, xy, xy, kTheta * scale);
  }
}
