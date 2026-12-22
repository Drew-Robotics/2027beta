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
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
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
    this(config, estimator, drive, log, simLog, Field.loadField(Fields.FRC_2026_REBUILT_WELDED));
  }

  Vision(
      VisionConfig config,
      PoseEstimator estimator,
      Drive drive,
      TelemetryTable log,
      TelemetryTable simLog,
      Field layout) {
    this.config = config;
    this.estimator = estimator;
    this.drive = drive;
    this.layout = layout;
    sim =
        RobotBase.isSimulation()
            ? Optional.of(
                new VisionSim(
                    layout, drive::sightTags, config.simSeed(), simLog.getTable("Vision")))
            : Optional.empty();

    var cameras = log.getTable("Cameras");
    for (var camera : config.cameras()) {
      var cameraLog = cameras.getTable(camera.name());
      // One sample per verdict even when it repeats the last, so they line up. Measurement and
      // Timestamp are one per verdict that had a pose: all but NoHeadingHistory.
      cameraLog.keepDuplicates("Measurement");
      cameraLog.keepDuplicates("Timestamp");
      cameraLog.keepDuplicates("Accepted");
      cameraLog.keepDuplicates("Reason");
      cameraLog.keepDuplicates("StdDevs");
      cameraLog.keepDuplicates("AverageTagDistance");
      cameraLog.keepDuplicates("TagCount");
      cameraLog.keepDuplicates("Strategy");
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
        var multiTag = feed.poses().estimateCoprocMultiTagPose(result);
        if (multiTag.isPresent()) {
          var solve = result.getMultiTagResult().orElseThrow();
          gate(feed, multiTag.get(), solve.fiducialIDsUsed.stream().map(Short::intValue).toList());
        } else if (config.singleTagFrames() && result.hasTargets()) {
          singleTag(feed, result);
        }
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

  // Range and bearing to the best target, turned into the field by our own heading at capture, so
  // the PnP rotation, and any ambiguity flip in it, is never read. PhotonLib's 1 s heading buffer
  // is reseeded each frame so ours, which covers the 1.5 s the estimator does, is the only one.
  private void singleTag(Feed feed, PhotonPipelineResult result) {
    double capture = result.getTimestampSeconds();
    var heading = estimator.headingAt(capture);
    if (heading.isEmpty()) {
      // The camera's own range to the tag, since there is no robot pose to measure it from.
      double distance = result.getBestTarget().getBestCameraToTarget().getTranslation().getNorm();
      logVerdict(feed, distance, 1, PoseStrategy.PNP_DISTANCE_TRIG_SOLVE, "NoHeadingHistory");
      return;
    }
    feed.poses().resetHeadingData(capture, heading.get());
    feed.poses()
        .estimatePnpDistanceTrigSolvePose(result)
        .ifPresent(pose -> gate(feed, pose, List.of(result.getBestTarget().fiducialId)));
  }

  // Over the tags the solve used, since the frame's targets also hold any it dropped.
  private void gate(Feed feed, EstimatedRobotPose estimate, List<Integer> tagIds) {
    double capture = estimate.timestampSeconds;
    double now = Timer.getMonotonicTimestamp();
    var tags = tagIds.stream().flatMap(id -> layout.getTagPose(id).stream()).toList();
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

    // With no tag in the layout the distance is infinite, and so is every std dev.
    double distance =
        PoseLimits.averageTagDistance(estimate.estimatedPose.plus(robotToCamera), tags);
    // One tag takes the model's single-tag branch: no height and no rotation, since the trig solve
    // hands back our own heading on the floor.
    int tagCount = estimate.strategy == PoseStrategy.PNP_DISTANCE_TRIG_SOLVE ? 1 : tagIds.size();

    feed.log().log("Measurement", estimate.estimatedPose, Pose3d.struct);
    feed.log().log("Timestamp", Seconds.of(capture));
    var stdDevs = logVerdict(feed, distance, tagCount, estimate.strategy, reason);
    if (reason.isEmpty()) {
      estimator.visionUpdate(estimate.estimatedPose, capture, stdDevs);
    }
  }

  // Every column kept with duplicates, in one place, so a rejection cannot leave one out.
  private Matrix<N4, N1> logVerdict(
      Feed feed, double distance, int tagCount, PoseStrategy strategy, String reason) {
    var stdDevs = config.stdDevModel().stdDevs(distance, tagCount, feed.mount().stdDevFactor());
    var log = feed.log();
    log.log("AverageTagDistance", Meters.of(distance));
    log.log("TagCount", tagCount);
    log.log("StdDevs", stdDevs.getData());
    log.log("Strategy", strategy.name());
    log.log("Accepted", reason.isEmpty());
    log.log("Reason", reason);
    return stdDevs;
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
