// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.trajectory.HolonomicTrajectory;

// A path as the planner solved it: where the robot goes, and what each wheel pushes with to get
// it there.
public record PlannedPath(HolonomicTrajectory trajectory, WheelForces forces) {}
