// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.util.List;
import org.wpilib.units.measure.AngularVelocity;

public record VisionConfig(
    List<Camera> cameras,
    StdDevModel stdDevModel,
    AngularVelocity maxYawRate,
    PoseLimits poseLimits,
    boolean singleTagFrames,
    long simSeed) {
  public VisionConfig(
      List<Camera> cameras, StdDevModel stdDevModel, AngularVelocity maxYawRate, long simSeed) {
    this(cameras, stdDevModel, maxYawRate, VisionConstants.POSE_LIMITS, true, simSeed);
  }

  public VisionConfig withSimSeed(long seed) {
    return new VisionConfig(cameras, stdDevModel, maxYawRate, poseLimits, singleTagFrames, seed);
  }

  public VisionConfig withSingleTagFrames(boolean enabled) {
    return new VisionConfig(cameras, stdDevModel, maxYawRate, poseLimits, enabled, simSeed);
  }
}
