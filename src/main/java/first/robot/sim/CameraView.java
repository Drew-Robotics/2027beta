// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import org.wpilib.math.geometry.Pose3d;

// A pinhole camera's field pose, +X forward, +Y left and +Z up, and its full fields of view.
public record CameraView(Pose3d pose, double horizontalFovRadians, double verticalFovRadians) {}
