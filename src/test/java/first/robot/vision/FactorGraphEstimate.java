// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import org.photonvision.estimation.TargetModel;
import org.photonvision.jni.GTSAMConcurrentLocalizer;
import org.photonvision.jni.GTSAMExtras;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N6;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.runtime.RuntimeLoader;

// PhotonVision's factor-graph localizer, logged beside our estimate and never fused into it: the
// graph already holds the odometry. Its clock is microseconds and ours is nanoseconds.
final class FactorGraphEstimate implements AutoCloseable {
  // The standard deviations of one 5 ms odometry step and of a tag corner.
  record Noise(double stepMetres, double stepRadians, double cornerPx) {}

  private static final double SEED_METRES = 0.05;
  private static final double SEED_RADIANS = Math.toRadians(2);

  private final GTSAMConcurrentLocalizer localizer;
  private final GTSAMExtras.NoiseModel stepNoise;
  private final GTSAMExtras.NoiseModel cornerNoise;
  private final GTSAMExtras.NoiseModel seedNoise;
  private final Map<Camera, GTSAMExtras.Cal3S2> calibrations = new HashMap<>();
  private final TelemetryTable log;
  private Pose3d lastOdometry;
  private int failures;

  FactorGraphEstimate(Field layout, Noise noise, TelemetryTable log) {
    try {
      RuntimeLoader.loadLibrary("photonsamJNI");
    } catch (IOException e) {
      throw new IllegalStateException(e);
    }
    localizer = new GTSAMConcurrentLocalizer(layout, TargetModel.kAprilTag36h11);
    stepNoise = GTSAMExtras.NoiseModel.Diagonal(sigmas(noise.stepRadians(), noise.stepMetres()));
    seedNoise = GTSAMExtras.NoiseModel.Diagonal(sigmas(SEED_RADIANS, SEED_METRES));
    cornerNoise =
        GTSAMExtras.NoiseModel.Diagonal(VecBuilder.fill(noise.cornerPx(), noise.cornerPx()));
    this.log = log;
  }

  // GTSAM orders a pose's tangent rotation first.
  private static Vector<N6> sigmas(double radians, double metres) {
    return VecBuilder.fill(radians, radians, radians, metres, metres, metres);
  }

  void reset(Pose3d pose, Pose3d odometry, long nanos) {
    lastOdometry = odometry;
    localizer.submitReset(pose, seedNoise, nanos / 1000);
    localizer.step();
  }

  void addOdometry(Pose3d odometry, long nanos) {
    localizer.submitOdometry(
        new Pose3d().plus(new Transform3d(lastOdometry, odometry)), stepNoise, nanos / 1000);
    lastOdometry = odometry;
  }

  void addFrame(Camera camera, PhotonPipelineResult frame, FrameFaults.Calibration calibration) {
    var k = calibration.intrinsics();
    var cal =
        calibrations.computeIfAbsent(
            camera,
            c ->
                GTSAMExtras.Cal3S2.FromDoubles(
                    k.get(0, 0), k.get(1, 1), 0, k.get(0, 2), k.get(1, 2)));
    for (var target : frame.targets) {
      var corners = new double[8];
      for (int i = 0; i < 4; i++) {
        corners[2 * i] = target.getDetectedCorners().get(i).x;
        corners[2 * i + 1] = target.getDetectedCorners().get(i).y;
      }
      localizer.submitTagObservation(
          frame.metadata.captureTimestampNanos / 1000,
          target.getFiducialId(),
          corners,
          cal,
          camera.robotToCamera(),
          cornerNoise);
    }
  }

  Pose3d step() {
    // An unsolvable graph throws and leaves the last pose standing, as it would on the robot.
    try {
      localizer.step();
      // Roll, pitch, yaw, then x, y, z, along the robot's axes.
      log.log("StdDevs", localizer.getPoseComponentStdDevs().getData());
    } catch (RuntimeException e) {
      failures++;
    }
    var pose = localizer.getLatestWorldToBody();
    log.log("EstimatedPose", pose, Pose3d.struct);
    return pose;
  }

  int failures() {
    return failures;
  }

  @Override
  public void close() {
    localizer.close();
    stepNoise.close();
    cornerNoise.close();
    seedNoise.close();
    calibrations.values().forEach(GTSAMExtras.Cal3S2::close);
  }
}
