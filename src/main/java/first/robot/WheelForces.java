// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.geometry.Translation2d;

// The force the planner asked of each wheel along a path, in newtons, robot-relative and in corner
// order: front left, front right, back left, back right. Robot-relative is what survives the
// Choreo-to-field half turn and the alliance flip unchanged.
public final class WheelForces {
  private static final int MODULES = 4;
  // A reflection swaps the robot's left and right.
  private static final int[] MIRRORED_MODULE = {1, 0, 3, 2};

  private final double[] seconds;
  private final Translation2d[][] forces;

  public WheelForces(double[] seconds, Translation2d[][] forces) {
    if (seconds.length < 2 || forces.length != seconds.length) {
      throw new IllegalArgumentException("Wheel forces need a force per sample and two samples");
    }
    this.seconds = seconds.clone();
    this.forces = new Translation2d[forces.length][];
    for (int sample = 0; sample < forces.length; sample++) {
      if (forces[sample].length != MODULES) {
        throw new IllegalArgumentException("Wheel forces need four wheels in every sample");
      }
      this.forces[sample] = forces[sample].clone();
    }
  }

  // Held at the first and last samples outside the path's own time.
  public Translation2d at(double time, int module) {
    int before = 0;
    while (before < seconds.length - 2 && seconds[before + 1] < time) {
      before++;
    }
    double span = seconds[before + 1] - seconds[before];
    double fraction = span > 0 ? Math.clamp((time - seconds[before]) / span, 0, 1) : 0;
    return forces[before][module].interpolate(forces[before + 1][module], fraction);
  }

  // Across the field's long axis: left and right wheels trade places and sideways force reverses.
  public WheelForces mirrored() {
    var mirrored = new Translation2d[forces.length][MODULES];
    for (int sample = 0; sample < forces.length; sample++) {
      for (int module = 0; module < MODULES; module++) {
        var force = forces[sample][MIRRORED_MODULE[module]];
        mirrored[sample][module] = new Translation2d(force.getX(), -force.getY());
      }
    }
    return new WheelForces(seconds, mirrored);
  }
}
