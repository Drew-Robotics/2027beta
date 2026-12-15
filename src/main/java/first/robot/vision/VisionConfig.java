// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.util.List;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.units.measure.AngularVelocity;

public record VisionConfig(
    List<Camera> cameras,
    Matrix<N4, N1> multiTagStdDevs,
    AngularVelocity maxYawRate,
    long simSeed) {
  public VisionConfig withSimSeed(long seed) {
    return new VisionConfig(cameras, multiTagStdDevs, maxYawRate, seed);
  }
}
