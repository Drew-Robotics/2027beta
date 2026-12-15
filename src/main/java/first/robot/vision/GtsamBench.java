// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.io.IOException;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.LongConsumer;
import org.photonvision.estimation.TargetModel;
import org.photonvision.jni.GTSAMConcurrentLocalizer;
import org.photonvision.jni.GTSAMExtras;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Nat;
import org.wpilib.system.RobotController;
import org.wpilib.system.Threads;
import org.wpilib.util.runtime.RuntimeLoader;

// Bench measurement for PhotonVision#2668's factor-graph localizer: what one optimize costs on
// SystemCore, and what running it does to our own loop. It drives a scripted trajectory, feeds the
// localizer odometry and simulated tag corners, and prints a summary per phase to stdout, which
// reaches the journal with no Driver Station attached.
//
// Only the submits run in the robot loop, as they would in real code. The camera simulation and
// the optimize run on threads dropped to normal scheduling: a thread inherits the robot loop's
// real-time policy, and busy real-time threads starved the bench into a watchdog reset.
public final class GtsamBench implements AutoCloseable {
  public static final boolean ENABLED = false;

  // Memory diagnosis: A runs each piece alone with default malloc, B the full run with two arenas.
  private static final boolean LIMIT_ARENAS = false;

  private record Phase(
      String name, boolean localizer, boolean tags, int cameras, double odometryHz) {}

  private static final List<Phase> PHASES =
      LIMIT_ARENAS
          ? List.of(new Phase("full, 2 arenas", true, true, 1, 200))
          : List.of(
              new Phase("baseline", false, false, 0, 0),
              new Phase("camera sim only", false, false, 1, 0),
              new Phase("odometry only", true, false, 0, 200),
              new Phase("full", true, true, 1, 200));
  private static final double PHASE_SECONDS = 60;
  // The bench has no swap: past this the harness stops itself, well before the OOM killer and the
  // hardware watchdog get involved.
  private static final long RSS_LIMIT_MB = 3000;
  private static final long STEP_PERIOD_NANOS = 20_000_000;
  private static final long FRAME_PERIOD_NANOS = 20_000_000;

  private static final double CIRCLE_RADIUS = 3.0;
  private static final double SPEED = 2.0;
  private static final double SPIN_RAD_PER_S = Math.toRadians(90);

  // Same placeholder camera as VisionSim, so the corners are what our sim would produce.
  private static final int WIDTH = 1280;
  private static final int HEIGHT = 800;
  private static final Rotation2d DIAGONAL_FOV = Rotation2d.fromDegrees(70);
  private static final double CORNER_ERROR_PX = 0.25;
  private static final double CORNER_ERROR_STD_DEV_PX = 0.08;
  private static final long LATENCY_NANOS = 30_000_000;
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
  private final Stats frameNanos = new Stats();
  private final Stats loopNanos = new Stats();
  private final Stats submitNanos = new Stats();
  private final Stats readNanos = new Stats();
  private final Stats errorMetres = new Stats();
  private final AtomicInteger stepFailures = new AtomicInteger();
  private final ConcurrentLinkedQueue<Sighting> sightings = new ConcurrentLinkedQueue<>();

  private record BenchCamera(
      Camera mount, double fx, double fy, double cx, double cy, GTSAMExtras.Cal3S2 calibration) {}

  private record Sighting(long captureMicros, int tagId, double[] corners, BenchCamera camera) {}

  private int phaseIndex = -1;
  private long phaseStartNanos;
  private long lastLoopNanos;
  private long lastOdometryNanos;
  private Pose3d lastOdometryPose;
  private int tagsSubmitted;
  private GTSAMConcurrentLocalizer localizer;
  private final List<BenchCamera> cameras = new ArrayList<>();
  private final List<Thread> workers = new ArrayList<>();
  private volatile boolean running;
  private boolean stoppedForMemory;
  private long lastRssNanos;
  private long peakRssMb;
  private long startRssMb;
  private boolean finished;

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
    if (LIMIT_ARENAS) {
      // M_ARENA_MAX; set before the localizer starts its threads.
      System.out.println("[GtsamBench] mallopt(M_ARENA_MAX, 2): " + malloc("mallopt", -8, 2));
    }
    for (var tag : layout.getTags()) {
      targets.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }
    // The two configured cameras, then the same pair turned a quarter for phases with four.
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
    if (stoppedForMemory || finished) {
      return;
    }
    long now = RobotController.getMonotonicTime();
    if (now - lastRssNanos >= 1_000_000_000L) {
      lastRssNanos = now;
      long rss = rssMb();
      peakRssMb = Math.max(peakRssMb, rss);
      if (rss > RSS_LIMIT_MB) {
        System.out.printf("[GtsamBench] stopping: RSS %d MB in phase %d%n", rss, phaseIndex);
        stoppedForMemory = true;
        stopPhase();
        return;
      }
    }
    if (phaseIndex < 0 || (now - phaseStartNanos) / 1e9 > PHASE_SECONDS) {
      if (phaseIndex >= 0) {
        report();
      }
      if (phaseIndex == PHASES.size() - 1) {
        System.out.println("[GtsamBench] done");
        finished = true;
        return;
      }
      startPhase(phaseIndex + 1, now);
      return;
    }
    if (lastLoopNanos != 0) {
      loopNanos.add(now - lastLoopNanos);
    }
    lastLoopNanos = now;

    var phase = PHASES.get(phaseIndex);
    if (!phase.localizer()) {
      sightings.clear();
      return;
    }

    long submitStart = System.nanoTime();
    if ((now - lastOdometryNanos) / 1e9 >= 1 / phase.odometryHz() - 1e-4) {
      var pose = truePose(now);
      var delta = new Pose3d().plus(pose.minus(lastOdometryPose));
      localizer.submitOdometry(withNoise(delta), odometryNoise, now / 1000);
      lastOdometryPose = pose;
      lastOdometryNanos = now;
    }
    for (Sighting s; (s = sightings.poll()) != null; ) {
      if (!phase.tags()) {
        continue;
      }
      localizer.submitTagObservation(
          s.captureMicros(),
          s.tagId(),
          s.corners(),
          s.camera().calibration(),
          s.camera().mount().robotToCamera(),
          pixelNoise);
      tagsSubmitted++;
    }
    submitNanos.add(System.nanoTime() - submitStart);

    long readStart = System.nanoTime();
    long estimateMicros = localizer.getLatestTimestamp();
    var estimate = estimateMicros > 0 ? localizer.getLatestWorldToBody() : null;
    readNanos.add(System.nanoTime() - readStart);
    if (estimate != null) {
      errorMetres.add(
          estimate.getTranslation().getDistance(truePose(estimateMicros * 1000).getTranslation()));
    }
  }

  private void startPhase(int index, long now) {
    stopPhase();
    phaseIndex = index;
    var phase = PHASES.get(index);
    System.out.printf("[GtsamBench] phase %d: %s for %.0f s%n", index, phase, PHASE_SECONDS);
    phaseStartNanos = now;
    lastLoopNanos = 0;
    tagsSubmitted = 0;
    peakRssMb = 0;
    stepFailures.set(0);
    sightings.clear();
    for (var stats :
        List.of(stepNanos, frameNanos, loopNanos, submitNanos, readNanos, errorMetres)) {
      stats.clear();
    }
    startRssMb = rssMb();

    if (phase.localizer()) {
      localizer = new GTSAMConcurrentLocalizer(layout, TargetModel.kAprilTag36h11);
      lastOdometryPose = truePose(now);
      lastOdometryNanos = now;
      localizer.submitReset(lastOdometryPose, odometryNoise, now / 1000);
    }

    for (var mount : cameraMounts.subList(0, phase.cameras())) {
      var properties =
          new SimCameraProperties()
              .setCalibration(WIDTH, HEIGHT, DIAGONAL_FOV)
              .setCalibError(CORNER_ERROR_PX, CORNER_ERROR_STD_DEV_PX)
              .setRandomSeed(cameras.size());
      var k = properties.getIntrinsics();
      cameras.add(
          new BenchCamera(
              mount,
              k.get(0, 0),
              k.get(1, 1),
              k.get(0, 2),
              k.get(1, 2),
              GTSAMExtras.Cal3S2.FromDoubles(
                  k.get(0, 0), k.get(1, 1), 0, k.get(0, 2), k.get(1, 2))));
    }

    running = true;
    var stepping = localizer;
    if (stepping != null) {
      startWorker(
          "gtsam-bench-step",
          STEP_PERIOD_NANOS,
          start -> {
            try {
              stepping.step();
              stepNanos.add(System.nanoTime() - start);
            } catch (RuntimeException e) {
              if (stepFailures.getAndIncrement() == 0) {
                System.out.println("[GtsamBench] first step failure: " + e.getMessage());
              }
            }
          });
    }
    if (!cameras.isEmpty()) {
      startWorker("gtsam-bench-cameras", FRAME_PERIOD_NANOS, this::simulateFrames);
    }
  }

  // Every camera's frame for one capture instant, queued for the robot loop to submit.
  private void simulateFrames(long start) {
    long captureNanos = RobotController.getMonotonicTime() - LATENCY_NANOS;
    if (captureNanos < phaseStartNanos) {
      return;
    }
    var robotPose = truePose(captureNanos);
    for (var camera : cameras) {
      var cameraPose = robotPose.plus(camera.mount().robotToCamera());
      for (var target : targets) {
        var corners = project(camera, cameraPose, target);
        if (corners != null) {
          sightings.add(new Sighting(captureNanos / 1000, target.fiducialID, corners, camera));
        }
      }
    }
    frameNanos.add(System.nanoTime() - start);
  }

  // A pinhole projection of the tag's corners in TargetModel order, with PhotonVision's pixel
  // noise: what PhotonCameraSim produces for an undistorted camera, without its OpenCV calls,
  // whose native memory grew by gigabytes a minute on the bench.
  private double[] project(BenchCamera camera, Pose3d cameraPose, VisionTargetSim target) {
    var toCamera = target.getPose().getTranslation().minus(cameraPose.getTranslation());
    var tagNormal = new Translation3d(1, 0, 0).rotateBy(target.getPose().getRotation());
    if (toCamera.dot(tagNormal) >= 0) {
      return null;
    }
    var inverse = cameraPose.getRotation().inverse();
    double[] corners = new double[8];
    var vertices = target.getFieldVertices();
    for (int i = 0; i < 4; i++) {
      var p = vertices.get(i).minus(cameraPose.getTranslation()).rotateBy(inverse);
      // WPILib camera frame (x forward, y left, z up) to the optical frame.
      double x = -p.getY();
      double y = -p.getZ();
      double z = p.getX();
      if (z <= 0) {
        return null;
      }
      double u = camera.fx() * x / z + camera.cx();
      double v = camera.fy() * y / z + camera.cy();
      if (u < 0 || u > WIDTH || v < 0 || v > HEIGHT) {
        return null;
      }
      double error = CORNER_ERROR_PX + random.nextGaussian() * CORNER_ERROR_STD_DEV_PX;
      double angle = random.nextDouble() * 2 * Math.PI - Math.PI;
      corners[i * 2] = u + error * Math.cos(angle);
      corners[i * 2 + 1] = v + error * Math.sin(angle);
    }
    return corners;
  }

  @SuppressWarnings("deprecation")
  private void startWorker(String name, long periodNanos, LongConsumer work) {
    var worker =
        new Thread(
            () -> {
              Threads.setCurrentThreadPriority(0);
              long next = System.nanoTime();
              while (running) {
                work.accept(System.nanoTime());
                next += periodNanos;
                long wait = next - System.nanoTime();
                if (wait > 0) {
                  try {
                    Thread.sleep(wait / 1_000_000, (int) (wait % 1_000_000));
                  } catch (InterruptedException e) {
                    return;
                  }
                } else {
                  next = System.nanoTime();
                }
              }
            },
            name);
    worker.setDaemon(true);
    worker.start();
    workers.add(worker);
  }

  private void report() {
    var phase = PHASES.get(phaseIndex);
    long endRssMb = rssMb();
    stopPhase();
    malloc("malloc_trim", 0L);
    System.out.printf(
        "[GtsamBench] %s: rss MB start=%d end=%d peak=%d afterTrim=%d%n",
        phase.name(), startRssMb, endRssMb, peakRssMb, rssMb());
    System.out.printf(
        "[GtsamBench] localizer=%b cameras=%d odometryHz=%.0f tags=%d stepFailures=%d peakRssMb=%d"
            + " | step ms %s"
            + " | frame sim ms %s | loop ms %s | submit ms %s | read ms %s | error m %s%n",
        phase.localizer(),
        phase.cameras(),
        phase.odometryHz(),
        tagsSubmitted,
        stepFailures.get(),
        peakRssMb,
        stepNanos.summary(1e6),
        frameNanos.summary(1e6),
        loopNanos.summary(1e6),
        submitNanos.summary(1e6),
        readNanos.summary(1e6),
        errorMetres.summary(1));
  }

  // glibc only; elsewhere these are skipped.
  private static Optional<Integer> malloc(String function, Object... args) {
    var linker = Linker.nativeLinker();
    var symbol = linker.defaultLookup().find(function);
    if (symbol.isEmpty()) {
      return Optional.empty();
    }
    var arguments =
        Arrays.stream(args)
            .map(a -> a instanceof Long ? ValueLayout.JAVA_LONG : ValueLayout.JAVA_INT)
            .toArray(ValueLayout[]::new);
    MethodHandle handle =
        linker.downcallHandle(symbol.get(), FunctionDescriptor.of(ValueLayout.JAVA_INT, arguments));
    try {
      return Optional.of((int) handle.invokeWithArguments(args));
    } catch (Throwable e) {
      System.out.println("[GtsamBench] " + function + " failed: " + e);
      return Optional.empty();
    }
  }

  // Linux only; elsewhere the guard never trips.
  private static long rssMb() {
    try {
      for (var line : Files.readAllLines(Path.of("/proc/self/status"))) {
        if (line.startsWith("VmRSS:")) {
          return Long.parseLong(line.replaceAll("[^0-9]", "")) / 1024;
        }
      }
    } catch (IOException | NumberFormatException e) {
      return -1;
    }
    return -1;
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

  private void stopPhase() {
    running = false;
    for (var worker : workers) {
      try {
        worker.join();
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
      }
    }
    workers.clear();
    if (localizer != null) {
      localizer.close();
      localizer = null;
    }
    cameras.clear();
  }

  @Override
  public void close() {
    stopPhase();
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
