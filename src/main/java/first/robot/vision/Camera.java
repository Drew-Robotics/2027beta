// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import org.wpilib.math.geometry.Transform3d;

// stdDevFactor scales every std dev this camera's frames are given.
public record Camera(String name, Transform3d robotToCamera, double stdDevFactor) {
  public Camera(String name, Transform3d robotToCamera) {
    this(name, robotToCamera, 1.0);
  }
}
