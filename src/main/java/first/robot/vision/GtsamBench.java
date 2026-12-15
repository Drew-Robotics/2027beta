// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.concurrent.atomic.AtomicInteger;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.jni.GTSAMConcurrentLocalizer;
import org.photonvision.jni.GTSAMExtras;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Nat;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.util.runtime.RuntimeLoader;

// Bench measurement for PhotonVision#2668's factor-graph localizer: what one optimize costs on
// SystemCore, and what running it does to our own loop. It drives a scripted trajectory, feeds the
// localizer odometry and simulated tag corners, and prints a summary per phase to stdout, which
// reaches the journal with no Driver Station attached.
public final class GtsamBench implements AutoCloseable {
  public static final boolean ENABLED = false;

  private record Phase(int cameras, double odometryHz) {}

  private static final List<Phase> PHASES =
      List.of(new Phase(1, 200), new Phase(2, 200), new Phase(4, 200), new Phase(2, 50));
  private static final double PHASE_SECONDS = 60;
  private static final double STEP_PERIOD_SECONDS = 0.02;

  private static final double CIRCLE_RADIUS = 3.0;
  private static final double SPEED = 2.0;
  private static final double SPIN_RAD_PER_S = Math.toRadians(90);

  // Same placeholder camera as VisionSim, so the corners are what our sim would produce.
  private static final int WIDTH = 1280;
  private static final int HEIGHT = 800;
  private static final Rotation2d DIAGONAL_FOV = Rotation2d.fromDegrees(70);
  private static final double CORNER_ERROR_PX = 0.25;
  private static final double CORNER_ERROR_STD_DEV_PX = 0.08;
  private static final double LATENCY_MS = 30;
  private static final double PIXEL_SIGMA = 0.5;
  // Per odometry sample, in metres and radians.
  private static final double ODOMETRY_SIGMA = 0.002;

  // Built per instance: a static would call into JNI before nativesLoad() had run.
  private final GTSAMExtras.NoiseModel odometryNoise =
      GTSAMExtras.NoiseModel.Isotropic(Nat.N6(), ODOMETRY_SIGMA);
  private final GTSAMExtras.NoiseModel pixelNoise =
      GTSAMExtras.NoiseModel.Isotropic(Nat.N2(), PIXEL_SIGMA);

  private final Field layout;
  private final List<Camera> cameraMounts;
  private final List<VisionTargetSim> targets = new ArrayList<>();
  private final Random random = new Random(8852);
  private final Stats stepNanos = new Stats();
  private final Stats loopNanos = new Stats();
  private final Stats submitNanos = new Stats();
  private final Stats errorMetres = new Stats();

  private record BenchCamera(
      Camera mount, PhotonCamera camera, PhotonCameraSim sim, GTSAMExtras.Cal3S2 calibration) {}

  private int phaseIndex = -1;
  private long phaseStartNanos;
  private long lastLoopNanos;
  private long lastOdometryNanos;
  private Pose3d lastOdometryPose;
  private int tagsSeen;
  private final AtomicInteger stepFailures = new AtomicInteger();
  private GTSAMConcurrentLocalizer localizer;
  private Notifier stepper;
  private final List<BenchCamera> cameras = new ArrayList<>();

  public static boolean nativesLoad() {
    try {
      RuntimeLoader.loadLibrary("photonsamJNI");
      return true;
    } catch (IOException e) {
      System.out.println("[GtsamBench] off: " + e);
      return false;
    }
  }

  public GtsamBench(Field layout, List<Camera> mounts) {
    this.layout = layout;
    for (var tag : layout.getTags()) {
      targets.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }
    // The two configured cameras, then the same pair turned a quarter each way for phases with
    // four.
    var turned = new ArrayList<>(mounts);
    for (var mount : mounts) {
      var t = mount.robotToCamera();
      turned.add(
          new Camera(
              mount.name() + "-side",
              new Transform3d(
                  t.getTranslation().rotateBy(new Rotation3d(0, 0, Math.PI / 2)),
                  t.getRotation().rotateBy(new Rotation3d(0, 0, Math.PI / 2)))));
    }
    this.cameraMounts = turned;
  }

  public void periodic() {
    long now = RobotController.getMonotonicTime();
    if (phaseIndex < 0 || (now - phaseStartNanos) / 1e9 > PHASE_SECONDS) {
      if (phaseIndex >= 0) {
        report();
      }
      startPhase((phaseIndex + 1) % PHASES.size(), now);
      return;
    }
    if (lastLoopNanos != 0) {
      loopNanos.add(now - lastLoopNanos);
    }
    lastLoopNanos = now;

    long submitStart = System.nanoTime();
    var phase = PHASES.get(phaseIndex);
    if ((now - lastOdometryNanos) / 1e9 >= 1 / phase.odometryHz() - 1e-4) {
      var pose = truePose(now);
      var delta = new Pose3d().plus(pose.minus(lastOdometryPose));
      localizer.submitOdometry(withNoise(delta), odometryNoise, now / 1000);
      lastOdometryPose = pose;
      lastOdometryNanos = now;
    }
    for (var camera : cameras) {
      var entry = camera.sim().consumeNextEntryTime();
      if (entry.isEmpty()) {
        continue;
      }
      long captureNanos = now - (long) (LATENCY_MS * 1e6);
      if (captureNanos < phaseStartNanos) {
        continue;
      }
      var cameraPose = truePose(captureNanos).plus(camera.mount().robotToCamera());
      var result = camera.sim().process(LATENCY_MS, cameraPose, targets);
      for (var target : result.getTargets()) {
        double[] corners = new double[8];
        for (int i = 0; i < 4; i++) {
          corners[i * 2] = target.getDetectedCorners().get(i).x;
          corners[i * 2 + 1] = target.getDetectedCorners().get(i).y;
        }
        localizer.submitTagObservation(
            captureNanos / 1000,
            target.getFiducialId(),
            corners,
            camera.calibration(),
            camera.mount().robotToCamera(),
            pixelNoise);
        tagsSeen++;
      }
    }
    submitNanos.add(System.nanoTime() - submitStart);

    long estimateMicros = localizer.getLatestTimestamp();
    if (estimateMicros > 0) {
      var estimate = localizer.getLatestWorldToBody();
      errorMetres.add(
          estimate.getTranslation().getDistance(truePose(estimateMicros * 1000).getTranslation()));
    }
  }

  private void startPhase(int index, long now) {
    closeLocalizer();
    phaseIndex = index;
    System.out.printf(
        "[GtsamBench] phase %d: %s for %.0f s%n", index, PHASES.get(index), PHASE_SECONDS);
    phaseStartNanos = now;
    lastLoopNanos = 0;
    tagsSeen = 0;
    stepFailures.set(0);
    stepNanos.clear();
    loopNanos.clear();
    submitNanos.clear();
    errorMetres.clear();

    localizer = new GTSAMConcurrentLocalizer(layout, TargetModel.kAprilTag36h11);
    lastOdometryPose = truePose(now);
    lastOdometryNanos = now;
    localizer.submitReset(lastOdometryPose, odometryNoise, now / 1000);

    for (var mount : cameraMounts.subList(0, PHASES.get(index).cameras())) {
      var properties =
          new SimCameraProperties()
              .setCalibration(WIDTH, HEIGHT, DIAGONAL_FOV)
              .setCalibError(CORNER_ERROR_PX, CORNER_ERROR_STD_DEV_PX)
              .setFPS(50)
              .setAvgLatencyMs(LATENCY_MS)
              .setLatencyStdDevMs(0)
              .setRandomSeed(cameras.size());
      var camera = new PhotonCamera("gtsam-bench-" + mount.name());
      var sim = new PhotonCameraSim(camera, properties, layout);
      sim.enableRawStream(false);
      sim.enableProcessedStream(false);
      var k = properties.getIntrinsics();
      cameras.add(
          new BenchCamera(
              mount,
              camera,
              sim,
              GTSAMExtras.Cal3S2.FromDoubles(
                  k.get(0, 0), k.get(1, 1), 0, k.get(0, 2), k.get(1, 2))));
    }

    var stepping = localizer;
    stepper =
        new Notifier(
            () -> {
              long start = System.nanoTime();
              try {
                stepping.step();
                stepNanos.add(System.nanoTime() - start);
              } catch (RuntimeException e) {
                if (stepFailures.getAndIncrement() == 0) {
                  System.out.println("[GtsamBench] first step failure: " + e.getMessage());
                }
              }
            });
    stepper.startPeriodic(STEP_PERIOD_SECONDS);
  }

  private void report() {
    var phase = PHASES.get(phaseIndex);
    System.out.printf(
        "[GtsamBench] cameras=%d odometryHz=%.0f tags=%d stepFailures=%d | step ms %s | loop ms %s | submit ms %s"
            + " | error m %s%n",
        phase.cameras(),
        phase.odometryHz(),
        tagsSeen,
        stepFailures.get(),
        stepNanos.summary(1e6),
        loopNanos.summary(1e6),
        submitNanos.summary(1e6),
        errorMetres.summary(1));
  }

  // A circle around field centre, spinning as it goes, so tags enter and leave every camera.
  private static Pose3d truePose(long nanos) {
    double t = nanos / 1e9;
    double angle = SPEED / CIRCLE_RADIUS * t;
    return new Pose3d(
        new Translation3d(CIRCLE_RADIUS * Math.cos(angle), CIRCLE_RADIUS * Math.sin(angle), 0),
        new Rotation3d(0, 0, SPIN_RAD_PER_S * t));
  }

  private Pose3d withNoise(Pose3d delta) {
    return delta.plus(
        new Transform3d(
            new Translation3d(
                random.nextGaussian() * ODOMETRY_SIGMA, random.nextGaussian() * ODOMETRY_SIGMA, 0),
            new Rotation3d(0, 0, random.nextGaussian() * ODOMETRY_SIGMA)));
  }

  private void closeLocalizer() {
    if (stepper != null) {
      stepper.stop();
      stepper.close();
    }
    for (var camera : cameras) {
      camera.sim().close();
      camera.camera().close();
    }
    cameras.clear();
  }

  @Override
  public void close() {
    closeLocalizer();
  }

  private static final class Stats {
    private double[] values = new double[1024];
    private int count;

    synchronized void add(double value) {
      if (count == values.length) {
        values = Arrays.copyOf(values, count * 2);
      }
      values[count++] = value;
    }

    synchronized void clear() {
      count = 0;
    }

    synchronized String summary(double scale) {
      if (count == 0) {
        return "n=0";
      }
      var sorted = Arrays.copyOf(values, count);
      Arrays.sort(sorted);
      return String.format(
          "n=%d p50=%.3f p95=%.3f p99=%.3f max=%.3f",
          count,
          sorted[count / 2] / scale,
          sorted[(int) (count * 0.95)] / scale,
          sorted[(int) (count * 0.99)] / scale,
          sorted[count - 1] / scale);
    }
  }
}
