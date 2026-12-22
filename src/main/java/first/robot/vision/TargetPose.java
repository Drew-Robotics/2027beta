// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Seconds;

import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryTable;

// Where the robot is by one structure's tags alone, so a structure that stands off the layout
// carries this pose with it. The field's estimate starts it, and stands in while its tags are
// stale.
final class TargetPose {
  private static final double HOLD_SECONDS = VisionConstants.TARGET_HOLD.in(Seconds);

  private final Set<Integer> targetTags;
  private final PoseEstimator field;
  private final PoseEstimator own;
  private final Drive drive;
  private final TelemetryTable table;
  private double seeded = Double.NEGATIVE_INFINITY;
  private double seen = Double.NEGATIVE_INFINITY;

  TargetPose(Set<Integer> tags, PoseEstimator field, Drive drive, TelemetryTable log) {
    targetTags = Set.copyOf(tags);
    this.field = field;
    this.drive = drive;
    table = log;
    own =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            field.getEstimatedPose(),
            log);
    log.log("Tags", targetTags.stream().mapToLong(Integer::longValue).sorted().toArray());
  }

  Set<Integer> tags() {
    return targetTags;
  }

  PoseEstimator estimator() {
    return own;
  }

  void odometryUpdate() {
    own.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
  }

  // The seed is a reset, so it costs the frames already in flight. Waiting on them counts from the
  // seed, or each would seed it again and none would ever be accepted.
  void tagsInView() {
    double now = Timer.getMonotonicTimestamp();
    if (seeded < field.lastResetTimestamp() || now - Math.max(seen, seeded) > HOLD_SECONDS) {
      own.resetPose(field.getEstimatedPose());
      seeded = now;
    }
  }

  void accepted() {
    seen = Timer.getMonotonicTimestamp();
  }

  private boolean inUse() {
    return seen > seeded
        && seeded >= field.lastResetTimestamp()
        && Timer.getMonotonicTimestamp() - seen <= HOLD_SECONDS;
  }

  Pose2d get() {
    return inUse() ? own.getEstimatedPose() : field.getEstimatedPose();
  }

  void log() {
    table.log("InUse", inUse());
    table.log("Pose", get(), Pose2d.struct);
  }
}
