// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;

import java.util.List;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.VecBuilder;

public final class VisionConstants {
  private VisionConstants() {}

  // Placeholders until the cameras are mounted: one each way along the robot's long axis, tilted
  // up toward tag height. Nose-up is negative pitch.
  public static final VisionConfig VISION =
      new VisionConfig(
          List.of(
              new Camera(
                  "front",
                  new Transform3d(
                      0.30,
                      0.10,
                      0.25,
                      new Rotation3d(Degrees.zero(), Degrees.of(-15), Degrees.zero()))),
              new Camera(
                  "back",
                  new Transform3d(
                      -0.30,
                      -0.10,
                      0.25,
                      new Rotation3d(Degrees.zero(), Degrees.of(-15), Degrees.of(180))))),
          // x, y, z in metres and heading in radians.
          VecBuilder.fill(0.2, 0.2, 0.4, 0.5),
          DegreesPerSecond.of(360),
          0);
}
