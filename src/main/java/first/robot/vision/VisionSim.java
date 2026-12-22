// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Degrees;

import first.robot.sim.CameraView;
import first.robot.sim.TagSighting;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.TelemetryTable;

// PhotonLib's frame loop, run per camera rather than through VisionSystemSim, so each frame can be
// handed only the tags this camera could see from where the true pose put it.
final class VisionSim implements AutoCloseable {
  // An OV9281-class placeholder, none of it measured: 1280x800, 70 degrees diagonal, 50 fps,
  // 30 +/- 10 ms, 0.25 px of corner noise and no distortion.
  private static final int WIDTH = 1280;
  private static final int HEIGHT = 800;
  private static final Rotation2d DIAGONAL_FOV = Rotation2d.fromDegrees(70);
  private static final double FPS = 50;
  private static final double LATENCY_MS = 30;
  private static final double LATENCY_STD_DEV_MS = 10;
  private static final double CORNER_ERROR_PX = 0.25;
  private static final double CORNER_ERROR_STD_DEV_PX = 0.08;

  // Longer than the worst latency the properties above can draw.
  private static final double HISTORY_SECONDS = 0.5;

  private final List<CameraSim> cameras = new ArrayList<>();
  private final Field layout;
  private final Map<Integer, VisionTargetSim> targets = new HashMap<>();
  private final SightTags sightTags;
  private final long seed;
  private final TelemetryTable log;
  private final TimeInterpolatableBuffer<Pose3d> truePoses =
      TimeInterpolatableBuffer.createBuffer(HISTORY_SECONDS);

  private record CameraSim(Camera camera, PhotonCameraSim sim, TelemetryTable log) {}

  @FunctionalInterface
  interface SightTags {
    Optional<TagSighting> sight(CameraView camera, List<FieldTag> tags);
  }

  VisionSim(Field layout, SightTags sightTags, long seed, TelemetryTable log) {
    for (var tag : layout.getTags()) {
      targets.put(
          tag.getID(), new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }
    this.layout = layout;
    this.sightTags = sightTags;
    this.seed = seed;
    this.log = log;
  }

  void add(Camera camera, PhotonCamera photonCamera) {
    var properties =
        new SimCameraProperties()
            .setCalibration(WIDTH, HEIGHT, DIAGONAL_FOV)
            .setCalibError(CORNER_ERROR_PX, CORNER_ERROR_STD_DEV_PX)
            .setFPS(FPS)
            .setAvgLatencyMs(LATENCY_MS)
            .setLatencyStdDevMs(LATENCY_STD_DEV_MS)
            .setRandomSeed(seed + cameras.size());
    var sim = new PhotonCameraSim(photonCamera, properties, layout);
    // Each would otherwise draw every frame through OpenCV into a stream nobody is watching.
    sim.enableRawStream(false);
    sim.enableProcessedStream(false);

    var cameraLog = log.getTable(camera.name());
    // One sample per frame in each, so the three line up for a reader.
    cameraLog.keepDuplicates("VisibleTags");
    cameraLog.keepDuplicates("HiddenTags");
    cameraLog.keepDuplicates("HiddenBy");
    cameraLog.keepDuplicates("VisibleTagPoses");
    cameraLog.keepDuplicates("HiddenTagPoses");
    cameraLog.log("Resolution", new long[] {WIDTH, HEIGHT});
    cameraLog.log("DiagonalFov", DIAGONAL_FOV.getMeasure().in(Degrees));
    cameras.add(new CameraSim(camera, sim, cameraLog));
  }

  // Puts the tag the cameras see somewhere the layout does not say. Occlusion still uses the
  // layout.
  void moveTag(int id, Pose3d pose) {
    targets.get(id).setPose(pose);
  }

  void update(Pose3d truePose) {
    truePoses.addSample(RobotController.getMonotonicTime() / 1e9, truePose);

    for (var camera : cameras) {
      camera.log().log("TruePose", truePose.plus(camera.camera().robotToCamera()), Pose3d.struct);

      var entry = camera.sim().consumeNextEntryTime();
      if (entry.isEmpty()) {
        continue;
      }
      long entryNanos = entry.get();
      // Read per camera, after the entry: one camera's frame can take longer than another's whole
      // frame period, and an entry later than now stamps a capture in the future.
      long now = RobotController.getMonotonicTime();
      double latencyMs = camera.sim().prop.estLatencyMs();
      double captureSeconds = entryNanos / 1e9 - latencyMs / 1e3;
      var robotAtCapture = truePoses.getSample(captureSeconds).orElse(truePose);
      var cameraAtCapture = robotAtCapture.plus(camera.camera().robotToCamera());

      // process stamps the capture as now minus the latency it is given, and the frame was due at
      // the entry time, up to a loop before now.
      var result =
          camera
              .sim()
              .process(
                  latencyMs + (now - entryNanos) / 1e6,
                  cameraAtCapture,
                  visibleTags(camera, cameraAtCapture));
      camera.sim().submitProcessedFrame(result, entryNanos);
    }
  }

  private List<VisionTargetSim> visibleTags(CameraSim camera, Pose3d pose) {
    var prop = camera.sim().prop;
    var sighting =
        sightTags
            .sight(
                new CameraView(
                    pose, prop.getHorizFOV().getRadians(), prop.getVertFOV().getRadians()),
                layout.getTags())
            .orElseThrow();
    var hidden = sighting.hidden();
    var log = camera.log();
    log.log("VisibleTags", sighting.visible().stream().mapToLong(Integer::longValue).toArray());
    log.log("HiddenTags", hidden.stream().mapToLong(TagSighting.Hidden::id).toArray());
    log.log("HiddenBy", hidden.stream().map(TagSighting.Hidden::hiddenBy).toArray(String[]::new));
    log.log("VisibleTagPoses", tagPoses(sighting.visible()), Pose3d.struct);
    log.log(
        "HiddenTagPoses",
        tagPoses(hidden.stream().map(TagSighting.Hidden::id).toList()),
        Pose3d.struct);
    return sighting.visible().stream().map(targets::get).toList();
  }

  private Pose3d[] tagPoses(List<Integer> ids) {
    return ids.stream().map(id -> targets.get(id).getPose()).toArray(Pose3d[]::new);
  }

  @Override
  public void close() {
    for (var camera : cameras) {
      camera.sim().close();
    }
  }
}
