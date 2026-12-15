// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Meters;

import first.robot.FieldConstants;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.measure.Distance;

// Checks a measurement against the field alone, never the estimate, so a bad estimate cannot lock
// vision out (docs/research/vision-filtering.md section 5).
public record PoseLimits(
    Distance fieldMargin, Distance minHeight, Distance maxHeight, Distance maxTagDistance) {
  String reason(Pose3d robot, Transform3d robotToCamera, List<Pose3d> tags) {
    // WPILib's field frame is centred.
    double halfLength = FieldConstants.FIELD_LENGTH.in(Meters) / 2 + fieldMargin.in(Meters);
    double halfWidth = FieldConstants.FIELD_WIDTH.in(Meters) / 2 + fieldMargin.in(Meters);
    if (Math.abs(robot.getX()) > halfLength || Math.abs(robot.getY()) > halfWidth) {
      return "OutsideField";
    }
    if (robot.getZ() < minHeight.in(Meters) || robot.getZ() > maxHeight.in(Meters)) {
      return "OffTheFloor";
    }
    if (averageTagDistance(robot.plus(robotToCamera), tags) > maxTagDistance.in(Meters)) {
      return "TagsTooFar";
    }
    return "";
  }

  // From the solved camera pose. With no tag the distance is infinite.
  static double averageTagDistance(Pose3d camera, List<Pose3d> tags) {
    return tags.stream()
        .mapToDouble(tag -> tag.getTranslation().getDistance(camera.getTranslation()))
        .average()
        .orElse(Double.POSITIVE_INFINITY);
  }
}
