// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.telemetry.TelemetryTable;

// One condition: the current vision path and the factor graph, both handed the same faulted
// frames, the same believed mounts and calibration, and the same odometry.
final class EstimatorTrial implements AutoCloseable {
  record Condition(
      String name,
      FrameFaults faults,
      Transform3d mountError,
      double wheelScale,
      FactorGraphEstimate.Noise noise,
      double stdDevScale,
      Set<Integer> onlyTags,
      FactorGraphEstimate.Movable movable) {
    Condition(
        String name,
        FrameFaults faults,
        Transform3d mountError,
        double wheelScale,
        FactorGraphEstimate.Noise noise,
        double stdDevScale) {
      this(
          name,
          faults,
          mountError,
          wheelScale,
          noise,
          stdDevScale,
          Set.of(),
          FactorGraphEstimate.Movable.NONE);
    }
  }

  private record Feed(Camera believed, PhotonCameraSim publisher) {}

  // Frames wait here for the loop after the one that published them, as NetworkTables makes Vision.
  record Arrival(double time, Camera camera, PhotonPipelineResult frame) {}

  final Condition condition;
  final PoseEstimator current;
  // The current path's odometry with no vision in it, which is what the graph is given: both leave
  // out slipping wheels.
  private final PoseEstimator odometry;
  final List<Pose3d> currentPoses = new ArrayList<>();
  final List<Pose3d> graphPoses = new ArrayList<>();
  final List<Pose3d> graphHubs = new ArrayList<>();
  final List<Arrival> received = new ArrayList<>();

  private final FactorGraphEstimate graph;
  private final Vision vision;
  private final Field layout;
  private final Random random;
  private final Map<String, Feed> feeds = new HashMap<>();
  private final Map<Camera, FrameFaults.Calibration> calibrations = new HashMap<>();
  private final List<Arrival> arrivals = new ArrayList<>();

  EstimatorTrial(
      Condition condition,
      List<Camera> mounts,
      Drive drive,
      Pose3d start,
      Field layout,
      long seed,
      TelemetryTable log) {
    this.condition = condition;
    this.layout = layout;
    random = new Random(seed);
    current =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            wheels(drive),
            start.toPose2d(),
            log.getTable("Current"));
    odometry =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            wheels(drive),
            start.toPose2d(),
            log.getTable("Odometry"));
    var believed = new ArrayList<Camera>();
    for (var mount : mounts) {
      // PhotonCamera finds its topics by name, so each condition's have their own.
      var camera =
          new Camera(
              condition.name() + "-" + mount.name(),
              mount.robotToCamera().plus(condition.mountError()));
      believed.add(camera);
      var publisher = new PhotonCameraSim(new PhotonCamera(camera.name()));
      publisher.enableRawStream(false);
      publisher.enableProcessedStream(false);
      feeds.put(mount.name(), new Feed(camera, publisher));
    }
    var config = VisionConstants.VISION;
    var model = config.stdDevModel();
    vision =
        new Vision(
            new VisionConfig(
                believed,
                new StdDevModel(
                    model.kXy() * condition.stdDevScale(),
                    model.kTheta() * condition.stdDevScale()),
                config.maxYawRate(),
                config.poseLimits(),
                config.singleTagFrames(),
                seed),
            current,
            drive,
            log.getTable("Vision"),
            log.getTable("Sim"));
    graph =
        new FactorGraphEstimate(
            layout, condition.noise(), condition.movable(), log.getTable("Gtsam"));
  }

  private SwerveModulePosition[] wheels(Drive drive) {
    return Arrays.stream(drive.getModulePositions())
        .map(p -> new SwerveModulePosition(p.distance * condition.wheelScale(), p.angle))
        .toArray(SwerveModulePosition[]::new);
  }

  void settle(Drive drive) {
    current.odometryUpdate(drive.getGyroOrientation(), wheels(drive));
    odometry.odometryUpdate(drive.getGyroOrientation(), wheels(drive));
  }

  void reset(Pose3d pose, long nanos) {
    current.resetPose(pose.toPose2d());
    graph.reset(pose, odometry.getEstimatedPose3d(), nanos);
  }

  void capture(
      double time, String mount, PhotonPipelineResult frame, FrameFaults.Calibration actual) {
    var feed = feeds.get(mount);
    var believed =
        calibrations.computeIfAbsent(feed.believed(), c -> condition.faults().believed(actual));
    var faulted = condition.faults().apply(frame, believed, layout, random);
    if (!condition.onlyTags().isEmpty()) {
      faulted = FrameFaults.only(condition.onlyTags(), faulted, believed, layout);
    }
    feed.publisher().submitProcessedFrame(faulted, frame.metadata.publishTimestampNanos);
    arrivals.add(new Arrival(time, feed.believed(), faulted));
  }

  void periodic(Drive drive, long nanos) {
    settle(drive);
    vision.periodic();
    graph.addOdometry(odometry.getEstimatedPose3d(), nanos);
    for (var arrival : arrivals) {
      graph.addFrame(arrival.camera(), arrival.frame(), calibrations.get(arrival.camera()));
    }
    received.addAll(arrivals);
    arrivals.clear();
  }

  void step() {
    current.log();
    currentPoses.add(current.getEstimatedPose3d());
    graphPoses.add(graph.step());
    graphHubs.add(graph.hub());
  }

  List<Double> stepMillis() {
    return graph.stepMillis();
  }

  int graphFailures() {
    return graph.failures();
  }

  @Override
  public void close() {
    vision.close();
    graph.close();
    feeds.values().forEach(feed -> feed.publisher().close());
  }
}
