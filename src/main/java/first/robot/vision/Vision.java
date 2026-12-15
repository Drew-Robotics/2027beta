// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.runtime.RuntimeLoader;

public final class Vision implements AutoCloseable {
  private final VisionConfig config;
  private final PoseEstimator estimator;
  private final Drive drive;
  private final List<Feed> feeds = new ArrayList<>();
  private final Optional<VisionSim> sim;
  private final Field layout;

  private record Feed(
      Camera mount, PhotonCamera camera, PhotonPoseEstimator poses, TelemetryTable log) {}

  public Vision(
      VisionConfig config,
      PoseEstimator estimator,
      Drive drive,
      TelemetryTable log,
      TelemetryTable simLog) {
    this.config = config;
    this.estimator = estimator;
    this.drive = drive;
    layout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    sim =
        RobotBase.isSimulation()
            ? Optional.of(
                new VisionSim(
                    layout, drive::sightTags, config.simSeed(), simLog.getTable("Vision")))
            : Optional.empty();

    var cameras = log.getTable("Cameras");
    for (var camera : config.cameras()) {
      var cameraLog = cameras.getTable(camera.name());
      // One sample per measurement even when it repeats the last, so the three line up.
      cameraLog.keepDuplicates("Accepted");
      cameraLog.keepDuplicates("Reason");
      cameraLog.keepDuplicates("StdDevs");
      cameraLog.keepDuplicates("AverageTagDistance");
      cameraLog.keepDuplicates("TagCount");
      // Not only because every frame is a sample: a protobuf entry logged on change shrinks its
      // buffer to the last message and then drops every longer one without a word.
      cameraLog.keepDuplicates("Result");
      cameraLog.keepDuplicates("TagPoses");
      cameraLog.keepDuplicates("TagCorners");
      cameraLog.log("RobotToCamera", camera.robotToCamera(), Transform3d.struct);

      var photonCamera = new PhotonCamera(camera.name());
      feeds.add(
          new Feed(
              camera,
              photonCamera,
              new PhotonPoseEstimator(layout, camera.robotToCamera()),
              cameraLog));
      sim.ifPresent(s -> s.add(camera, photonCamera));
    }
  }

  // PhotonCamera starts a time-sync server in photontargeting's native library and takes the
  // program down if it is missing, which it is on the bench Pi: the vendordep builds no linuxarm64.
  public static boolean nativesLoad() {
    try {
      RuntimeLoader.loadLibrary("photontargetingJNI");
      return true;
    } catch (IOException e) {
      return false;
    }
  }

  public void periodic() {
    for (var feed : feeds) {
      for (var result : feed.camera().getAllUnreadResults()) {
        feed.log().log("Result", result, PhotonPipelineResult.proto);
        feed.log().log("TagPoses", tagPoses(result.targets), Pose3d.struct);
        feed.log().log("TagCorners", corners(result.targets), Translation2d.struct);
        feed.poses()
            .estimateCoprocMultiTagPose(result)
            .ifPresent(pose -> gate(feed, pose, result.getMultiTagResult().orElseThrow()));
      }
      // PhotonLib publishes these only to NetworkTables, and a log cannot be re-projected without
      // them.
      feed.camera().getCameraMatrix().ifPresent(m -> feed.log().log("Intrinsics", m.getData()));
      feed.camera().getDistCoeffs().ifPresent(d -> feed.log().log("Distortion", d.getData()));
    }
  }

  private Pose3d[] tagPoses(List<PhotonTrackedTarget> targets) {
    return targets.stream()
        .flatMap(target -> layout.getTagPose(target.fiducialId).stream())
        .toArray(Pose3d[]::new);
  }

  // Pixels, four per tag in the order PhotonVision detected them.
  private static Translation2d[] corners(List<PhotonTrackedTarget> targets) {
    return targets.stream()
        .flatMap(target -> target.detectedCorners.stream())
        .map(corner -> new Translation2d(corner.x, corner.y))
        .toArray(Translation2d[]::new);
  }

  private void gate(Feed feed, EstimatedRobotPose estimate, MultiTargetPNPResult solve) {
    double capture = estimate.timestampSeconds;
    double now = Timer.getMonotonicTimestamp();
    // Over the tags the solve used, since the frame's targets also hold any it dropped.
    var tags =
        solve.fiducialIDsUsed.stream().flatMap(id -> layout.getTagPose(id).stream()).toList();
    var robotToCamera = feed.mount().robotToCamera();
    String reason;
    if (capture > now) {
      // A clock disagreement, and a window that ends before it starts throws.
      reason = "CapturedInTheFuture";
    } else if (capture < estimator.lastResetTimestamp()) {
      reason = "CapturedBeforeReset";
    } else {
      var yawRate = drive.maxAbsYawRate(capture, now);
      if (yawRate.isEmpty()) {
        reason = "NoYawRateHistory";
      } else if (yawRate.get().gt(config.maxYawRate())) {
        reason = "Spinning";
      } else {
        reason = config.poseLimits().reason(estimate.estimatedPose, robotToCamera, tags);
      }
    }
    boolean accepted = reason.isEmpty();

    // With no tag in the layout the distance is infinite, and so is every std dev.
    double distance =
        PoseLimits.averageTagDistance(estimate.estimatedPose.plus(robotToCamera), tags);
    int tagCount = solve.fiducialIDsUsed.size();
    var stdDevs = stdDevs(feed.mount(), distance, tagCount);

    var log = feed.log();
    log.log("Measurement", estimate.estimatedPose, Pose3d.struct);
    log.log("Timestamp", Seconds.of(capture));
    log.log("AverageTagDistance", Meters.of(distance));
    log.log("TagCount", tagCount);
    log.log("StdDevs", stdDevs.getData());
    log.log("Accepted", accepted);
    log.log("Reason", reason);
    if (accepted) {
      estimator.visionUpdate(estimate.estimatedPose, capture, stdDevs);
    }
  }

  // Sitting disabled, the robot is not moving, so vision is allowed to outweigh odometry and pull a
  // misplaced estimate onto where it was set down. A multiplier, so the model's shape survives.
  private Matrix<N4, N1> stdDevs(Camera mount, double distance, int tagCount) {
    var stdDevs = config.stdDevModel().stdDevs(distance, tagCount, mount.stdDevFactor());
    return RobotState.isDisabled()
        ? stdDevs.times(VisionConstants.DISABLED_STD_DEV_FACTOR)
        : stdDevs;
  }

  public void updateSim() {
    sim.ifPresent(s -> drive.truePose().ifPresent(s::update));
  }

  @Override
  public void close() {
    sim.ifPresent(VisionSim::close);
    for (var feed : feeds) {
      feed.camera().close();
    }
  }
}
