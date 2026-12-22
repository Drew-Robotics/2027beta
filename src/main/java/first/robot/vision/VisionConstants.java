// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import java.util.List;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.measure.Time;

public final class VisionConstants {
  private VisionConstants() {}

  // 6328's 2026 field margin and heights. The tag distance is past 5687's 6 m, because the std
  // devs already distrust range and the sim's far runs sit at 6.4-6.6 m (ADR 0012).
  public static final PoseLimits POSE_LIMITS =
      new PoseLimits(Meters.of(0.5), Meters.of(-0.5), Meters.of(1.0), Meters.of(7.0));

  // How long a target's own pose outlives its last tag, which goes out of view close up. Long
  // enough for the last metre and the score (ADR 0022).
  public static final Time TARGET_HOLD = Seconds.of(2.5);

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
          // 6328's 2026 starting points, not measured on this robot.
          new StdDevModel(0.01, 0.03),
          DegreesPerSecond.of(360),
          POSE_LIMITS,
          true,
          0);
}
