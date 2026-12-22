// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Seconds;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import first.robot.mechanisms.Drive;
import first.robot.vision.FactorGraphEstimate.Loss;
import first.robot.vision.FactorGraphEstimate.Movable;
import first.robot.vision.FactorGraphEstimate.Noise;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;
import org.photonvision.jni.GTSAMExtras;
import org.photonvision.simulation.PhotonCameraSim;
import org.wpilib.command3.Scheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// Two match-like jobs, a 2025 one and a 2026 one, for the current path and for the graph, each
// with and without a second estimate that sees only the target's tags.
abstract class MatchLog {
  private static final double LOOP = EstimatorComparison.LOOP;
  private static final int LOOPS_PER_STEP = 4;
  private static final double SETTLE = 1.0;
  // The target's own estimate stands in for the field's until this long after its last tag.
  private static final double TARGET_MEMORY = 2.5;
  private static final double RESEED_AFTER = 1.0;
  // No structure moves this far, so past it the target's estimate is wrong.
  private static final double APART_METRES = 0.5;
  // A hit with no tag since: a bump leaves it closer than this, a shove does not.
  private static final double APART_AFTER_HIT = 0.1;
  private static final double APART_RADIANS = Math.toRadians(15);
  private static final double WHEEL_SCALE = 1.01;
  private static final Noise CAUCHY = GtsamSweepLog.TUNED.with(Loss.CAUCHY, 3);
  private static final Noise HUBER = GtsamSweepLog.TUNED.with(Loss.HUBER, 3);

  private final long seed;
  private final StringBuilder lines = new StringBuilder();
  private TelemetryTable log;
  private Drive drive;
  private int runs;
  private double badTags;

  MatchLog(long seed) {
    this.seed = seed;
  }

  // ---- the jobs

  private record Shove(double time, double fx, double fy, Translation2d at) {}

  private interface Job extends EstimatorComparison.Script {
    List<Shove> shoves();

    default boolean blind(String camera, double t) {
      return false;
    }
  }

  // Drive up to one face of the hub, dressed as a reef, again and again.
  private static final class Reef implements Job {
    static final double CYCLE = 4.0;
    static final int CYCLES = 9;
    private static final double BRANCH = 0.164;
    private static final double STOP = 0.604 + 0.427 + 0.03;
    private final List<Pose2d> starts = new ArrayList<>();
    private final List<Pose2d> goals = new ArrayList<>();
    private final List<Shove> shoves = new ArrayList<>();
    private final boolean loseTag;

    Reef(long seed, boolean loseTag) {
      this.loseTag = loseTag;
      var random = new Random(seed);
      var centre = MovedField.RED_HUB.centre().toPose2d().getTranslation();
      for (int i = 0; i <= CYCLES; i++) {
        double bearing = Math.toRadians(60 * (random.nextDouble() - 0.5));
        double range = 2.8 + 0.8 * random.nextDouble();
        starts.add(
            new Pose2d(
                centre.plus(new Translation2d(range, new Rotation2d(bearing))),
                new Rotation2d(Math.PI + bearing)));
        goals.add(
            new Pose2d(
                centre.plus(new Translation2d(STOP, i % 2 == 0 ? BRANCH : -BRANCH)),
                Rotation2d.PI));
        if (i % 3 != 0 && i < CYCLES) {
          shoves.add(shove(random, i * CYCLE + 0.7));
        }
      }
    }

    @Override
    public double seconds() {
      return CYCLE * CYCLES;
    }

    @Override
    public Pose2d target(double t) {
      int i = Math.min((int) (t / CYCLE), CYCLES - 1);
      double into = t - i * CYCLE;
      if (into < 2.8) {
        return between(starts.get(i), goals.get(i), (into - 0.2) / 1.8);
      }
      return between(goals.get(i), starts.get(i + 1), (into - 2.8) / 1.2);
    }

    private static Pose2d between(Pose2d from, Pose2d to, double fraction) {
      double s = Math.clamp(fraction, 0, 1);
      double eased = s * s * (3 - 2 * s);
      return new Pose2d(
          from.getTranslation().interpolate(to.getTranslation(), eased),
          from.getRotation().interpolate(to.getRotation(), eased));
    }

    @Override
    public boolean blind(String camera, double t) {
      double into = t % CYCLE;
      int i = Math.min((int) (t / CYCLE), CYCLES - 1);
      return loseTag
          && !camera.equals("back")
          && into < 2.8
          && target(t).getTranslation().getDistance(goals.get(i).getTranslation()) < 0.5;
    }

    @Override
    public List<Shove> shoves() {
      return shoves;
    }
  }

  // Aim at the hub from 3 m to 5 m, turning the whole time, hit every four seconds.
  private static final class Shoot implements Job {
    static final double SECONDS = 24;
    private final List<Shove> shoves = new ArrayList<>();

    Shoot(long seed) {
      var random = new Random(seed);
      for (double t = 3; t < SECONDS - 1; t += 4) {
        shoves.add(shove(random, t));
      }
    }

    @Override
    public double seconds() {
      return SECONDS;
    }

    @Override
    public Pose2d target(double t) {
      double range = 4 + Math.sin(0.5 * t);
      double bearing = Math.toRadians(30) * Math.sin(0.6 * t);
      return new Pose2d(
          MovedField.RED_HUB
              .centre()
              .toPose2d()
              .getTranslation()
              .plus(new Translation2d(range, new Rotation2d(bearing))),
          new Rotation2d(bearing + Math.PI + Math.toRadians(15) * Math.sin(2 * Math.PI * 0.6 * t)));
    }

    @Override
    public List<Shove> shoves() {
      return shoves;
    }
  }

  private static Shove shove(Random random, double time) {
    var force = new Translation2d(1350, new Rotation2d(2 * Math.PI * random.nextDouble()));
    return new Shove(
        time,
        force.getX(),
        force.getY(),
        new Translation2d(0.35 * (random.nextInt(3) - 1), 0.35 * (random.nextInt(3) - 1)));
  }

  // ---- the methods

  // PLAIN starts the target's estimate again only when it is stale. GUARDED also does when it is
  // far
  // from the field's, and stands the field's in for it after a hit until a tag settles it.
  private enum Rule {
    PLAIN,
    GUARDED
  }

  private static final class Handover {
    private final Rule rule;
    private double seen = Double.NEGATIVE_INFINITY;
    private boolean hitSince;
    private boolean apart;

    Handover(Rule rule) {
      this.rule = rule;
    }

    void hit(boolean hit) {
      hitSince |= hit;
    }

    boolean sawTag(double t) {
      boolean restart = apart || t - seen > RESEED_AFTER;
      seen = t;
      hitSince = false;
      apart = false;
      return restart;
    }

    Pose3d choose(double t, Pose3d field, Pose3d target) {
      if (t - seen > TARGET_MEMORY) {
        return field;
      }
      if (rule == Rule.PLAIN) {
        return target;
      }
      double metres = ErrorSummary.translationError(target, field);
      double radians =
          target.toPose2d().getRotation().minus(field.toPose2d().getRotation()).getRadians();
      apart |= !hitSince && (metres > APART_METRES || Math.abs(radians) > APART_RADIANS);
      return apart || hitSince && metres > APART_AFTER_HIT ? field : target;
    }
  }

  private interface Method extends AutoCloseable {
    void settle();

    void reset(Pose3d pose, long nanos);

    void periodic(int loop, long nanos, boolean hit, List<EstimatorTrial.Arrival> arrivals);

    // The field estimate, then the one to use against the target.
    Pose3d[] step(double t);

    default double solveMillis() {
      return 0;
    }

    default int failures() {
      return 0;
    }

    @Override
    void close();
  }

  private SwerveModulePosition[] wheels() {
    return Arrays.stream(drive.getModulePositions())
        .map(p -> new SwerveModulePosition(p.distance * WHEEL_SCALE, p.angle))
        .toArray(SwerveModulePosition[]::new);
  }

  private PoseEstimator estimator(Pose3d start) {
    return new PoseEstimator(
        drive.getKinematics(),
        drive.getGyroOrientation(),
        wheels(),
        start.toPose2d(),
        log.getTable("Estimator"));
  }

  private final class Filter {
    final PoseEstimator estimator;
    final Vision vision;
    final Map<String, PhotonCameraSim> publishers = new HashMap<>();

    Filter(String prefix, Pose3d start, List<Camera> believed, Field layout) {
      estimator = estimator(start);
      var cameras = new ArrayList<Camera>();
      for (var camera : believed) {
        var named = new Camera(prefix + camera.name(), camera.robotToCamera());
        cameras.add(named);
        var publisher = new PhotonCameraSim(new PhotonCamera(named.name()));
        publisher.enableRawStream(false);
        publisher.enableProcessedStream(false);
        publishers.put(camera.name(), publisher);
      }
      var config = VisionConstants.VISION;
      vision =
          new Vision(
              new VisionConfig(
                  cameras,
                  config.stdDevModel(),
                  config.maxYawRate(),
                  config.poseLimits(),
                  config.singleTagFrames(),
                  seed),
              estimator,
              drive,
              log.getTable("Vision"),
              log.getTable("Sim"),
              layout);
    }

    void publish(EstimatorTrial.Arrival arrival) {
      publishers
          .get(arrival.camera().name())
          .submitProcessedFrame(arrival.frame(), arrival.frame().metadata.publishTimestampNanos);
    }

    void close() {
      vision.close();
      publishers.values().forEach(PhotonCameraSim::close);
    }
  }

  private final class Current implements Method {
    private final Filter field;
    private final Filter target;
    private final Set<Integer> targetTags;
    private final Field layout;
    private final FrameFaults.Calibration calibration;
    private final Handover handing;

    Current(
        String prefix,
        Pose3d start,
        List<Camera> believed,
        Set<Integer> targetTags,
        Field layout,
        FrameFaults.Calibration calibration,
        Rule rule) {
      handing = new Handover(rule);
      field = new Filter(prefix + "f", start, believed, layout);
      target = new Filter(prefix + "t", start, believed, layout);
      this.targetTags = targetTags;
      this.layout = layout;
      this.calibration = calibration;
    }

    @Override
    public void settle() {
      field.estimator.odometryUpdate(drive.getGyroOrientation(), wheels());
      target.estimator.odometryUpdate(drive.getGyroOrientation(), wheels());
    }

    @Override
    public void reset(Pose3d pose, long nanos) {
      field.estimator.resetPose(pose.toPose2d());
      target.estimator.resetPose(pose.toPose2d());
    }

    @Override
    public void periodic(int loop, long nanos, boolean hit, List<EstimatorTrial.Arrival> arrivals) {
      settle();
      handing.hit(hit);
      for (var arrival : arrivals) {
        field.publish(arrival);
        var frame = FrameFaults.only(targetTags, arrival.frame(), calibration, layout);
        if (frame.hasTargets()) {
          if (handing.sawTag(loop * LOOP)) {
            target.estimator.resetPose(field.estimator.getEstimatedPose());
          }
          target.publish(new EstimatorTrial.Arrival(arrival.time(), arrival.camera(), frame));
        }
      }
      field.vision.periodic();
      target.vision.periodic();
    }

    @Override
    public Pose3d[] step(double t) {
      var pose = field.estimator.getEstimatedPose3d();
      return new Pose3d[] {pose, handing.choose(t, pose, target.estimator.getEstimatedPose3d())};
    }

    @Override
    public void close() {
      field.close();
      target.close();
    }
  }

  private record Setup(String name, Noise noise, int loopsPerState, boolean loosen, Rule rule) {}

  private final class Graphs implements Method {
    private final Setup setup;
    private final PoseEstimator odometry;
    private final FactorGraphEstimate field;
    private final FactorGraphEstimate target;
    private final Set<Integer> targetTags;
    private final Field layout;
    private final FrameFaults.Calibration calibration;
    private final GTSAMExtras.NoiseModel firm;
    private final GTSAMExtras.NoiseModel loose;
    private final GTSAMExtras.NoiseModel handover;
    private final Handover handing;
    private boolean disturbed;
    private long lastNanos;
    private double solveMillis;

    Graphs(
        Setup setup,
        Pose3d start,
        Set<Integer> targetTags,
        Field layout,
        FrameFaults.Calibration calibration) {
      this.setup = setup;
      handing = new Handover(setup.rule());
      this.targetTags = targetTags;
      this.layout = layout;
      this.calibration = calibration;
      odometry = estimator(start);
      field = new FactorGraphEstimate(layout, setup.noise(), Movable.NONE, log.getTable("F"));
      target = new FactorGraphEstimate(layout, setup.noise(), Movable.NONE, log.getTable("T"));
      double root = Math.sqrt(setup.loopsPerState());
      double radians = setup.noise().stepRadians() * root;
      firm = planar(radians, setup.noise().stepMetres() * root);
      // The wheels lie in a hit; the gyro does not.
      loose = planar(radians, 0.05 * root / 2);
      handover = planar(Math.toRadians(3), 0.15);
    }

    // The robot stays on the floor.
    private static GTSAMExtras.NoiseModel planar(double radians, double metres) {
      return GTSAMExtras.NoiseModel.Diagonal(
          VecBuilder.fill(1e-4, 1e-4, radians, metres, metres, 1e-4));
    }

    @Override
    public void settle() {
      odometry.odometryUpdate(drive.getGyroOrientation(), wheels());
    }

    @Override
    public void reset(Pose3d pose, long nanos) {
      field.reset(pose, odometry.getEstimatedPose3d(), nanos);
      fieldPose = pose;
      fieldOdometry = odometry.getEstimatedPose3d();
      target.reset(pose, odometry.getEstimatedPose3d(), nanos);
    }

    @Override
    public void periodic(int loop, long nanos, boolean hit, List<EstimatorTrial.Arrival> arrivals) {
      settle();
      disturbed |= hit || odometry.slipping();
      handing.hit(hit);
      if (loop % setup.loopsPerState() == 0) {
        var noise = setup.loosen() && disturbed ? loose : firm;
        field.addOdometry(odometry.getEstimatedPose3d(), noise, nanos);
        target.addOdometry(odometry.getEstimatedPose3d(), noise, nanos);
        disturbed = false;
        lastNanos = nanos;
      }
      waiting.addAll(arrivals);
      // Between states a frame would land past the newest one, which the localizer drops.
      if (loop % setup.loopsPerState() != 0) {
        return;
      }
      for (var arrival : waiting) {
        field.addFrame(arrival.camera(), arrival.frame(), calibration);
        var frame = FrameFaults.only(targetTags, arrival.frame(), calibration, layout);
        if (frame.hasTargets()) {
          if (handing.sawTag(loop * LOOP)) {
            target.reseed(
                fieldPose.plus(new Transform3d(fieldOdometry, odometry.getEstimatedPose3d())),
                handover,
                odometry.getEstimatedPose3d(),
                nanos);
          }
          target.addFrame(arrival.camera(), frame, calibration);
        }
      }
      waiting.clear();
    }

    private final List<EstimatorTrial.Arrival> waiting = new ArrayList<>();
    private Pose3d fieldPose;
    private Pose3d fieldOdometry;

    @Override
    public Pose3d[] step(double t) {
      long began = System.nanoTime();
      int thrown = field.failures();
      fieldPose = field.step();
      if (field.failures() > thrown) {
        field.reseed(fieldPose, handover, odometry.getEstimatedPose3d(), lastNanos);
      }
      thrown = target.failures();
      fieldOdometry = odometry.getEstimatedPose3d();
      var targetPose = target.step();
      if (target.failures() > thrown) {
        handing.apart = true;
      }
      solveMillis = (System.nanoTime() - began) / 1e6;
      return new Pose3d[] {fieldPose, handing.choose(t, fieldPose, targetPose)};
    }

    @Override
    public double solveMillis() {
      return solveMillis;
    }

    @Override
    public int failures() {
      return field.failures() + target.failures();
    }

    @Override
    public void close() {
      field.close();
      target.close();
      firm.close();
      loose.close();
      handover.close();
    }
  }

  // ---- the run

  // 2025's reef has one low tag in the middle of each face.
  private static Field reefLayout() {
    var official = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    var tags = new ArrayList<FieldTag>();
    for (var tag : official.getTags()) {
      if (Set.of(3, 8, 9, 11, 19, 24, 25, 27).contains(tag.getID())) {
        continue;
      }
      var pose = tag.getPose();
      boolean onHub = Set.of(2, 4, 5, 10, 18, 20, 21, 26).contains(tag.getID());
      tags.add(
          new FieldTag(
              tag.getID(),
              onHub ? new Pose3d(pose.getX(), pose.getY(), 0.308, pose.getRotation()) : pose));
    }
    return new Field(
        "reef-like",
        "2025",
        "test",
        null,
        official.getFieldLength(),
        official.getFieldWidth(),
        "FRC",
        tags);
  }

  private static Camera mount(String name, double x, double y, double z, double pitch, double yaw) {
    return new Camera(
        name,
        new Transform3d(x, y, z, new Rotation3d(0, Math.toRadians(pitch), Math.toRadians(yaw))));
  }

  private static final List<Camera> REEF_CAMERAS =
      List.of(
          mount("left", 0.10, 0.28, 0.22, -8, -15),
          mount("right", 0.10, -0.28, 0.22, -8, 15),
          mount("back", -0.30, -0.10, 0.25, -15, 180));

  private record Outage(double from, double to) {}

  // Another robot in the way.
  private static List<Outage> outages(Random random, double seconds) {
    var all = new ArrayList<Outage>();
    double t = 0;
    while (t < seconds) {
      t += -2.5 * Math.log(1 - random.nextDouble());
      double length = 0.3 + 0.7 * random.nextDouble();
      all.add(new Outage(t, t + length));
      t += length;
    }
    return all;
  }

  private void run(String name, Job job, Field layout, List<Camera> mounts, MovedField field) {
    var random = new Random(seed * 7919);
    var prefix = "m" + runs++ + "-";
    var start = job.target(0);
    drive.placeInSim(start);
    var world = new VisionSim(layout, drive::sightTags, seed, log.getTable("Base"));
    var frames = new HashMap<String, PhotonCamera>();
    var believed = new ArrayList<Camera>();
    var blocked = new HashMap<String, List<Outage>>();
    for (var mount : mounts) {
      var camera = new PhotonCamera(prefix + mount.name());
      world.add(new Camera(camera.getName(), mount.robotToCamera()), camera);
      frames.put(mount.name(), camera);
      blocked.put(mount.name(), outages(random, job.seconds()));
      double metres = 0.003;
      double radians = Math.toRadians(0.4);
      believed.add(
          new Camera(
              mount.name(),
              mount
                  .robotToCamera()
                  .plus(
                      new Transform3d(
                          metres * random.nextGaussian(),
                          metres * random.nextGaussian(),
                          metres * random.nextGaussian(),
                          new Rotation3d(
                              radians * random.nextGaussian(),
                              radians * random.nextGaussian(),
                              radians * random.nextGaussian())))));
    }
    var tags = Set.copyOf(MovedField.RED_HUB.tags());
    var guess =
        new Pose3d(
            start.plus(
                new Transform2d(
                    0.04 * random.nextGaussian(),
                    0.04 * random.nextGaussian(),
                    new Rotation2d(Math.toRadians(1.5) * random.nextGaussian()))));

    var methods = new java.util.LinkedHashMap<String, Method>();
    FrameFaults.Calibration calibration = null;
    var pending = new ArrayList<EstimatorTrial.Arrival>();
    var truths = new ArrayDeque<Pose2d>();
    var odometryPoses = new ArrayDeque<Pose2d>();
    var reference = estimator(guess);
    double hitUntil = -1;
    double yawRate = 0;

    int settle = (int) Math.round(SETTLE / LOOP);
    int loops = (int) Math.round(job.seconds() / LOOP);
    for (int i = -settle; i < loops; i++) {
      double t = i * LOOP;
      long nanos = RobotController.getMonotonicTime();
      drive.updateSteerSeeds();
      drive.updateYawRateHistory();
      var truth = drive.truePose().orElseThrow();
      reference.odometryUpdate(drive.getGyroOrientation(), wheels());
      if (i == 0) {
        calibration = FrameFaults.Calibration.of(frames.values().iterator().next()).orElseThrow();
        for (var rule : Rule.values()) {
          methods.put(
              "current " + rule,
              new Current(prefix + rule, guess, believed, tags, layout, calibration, rule));
        }
        for (var setup :
            List.of(
                new Setup("cauchy PLAIN", CAUCHY, 4, true, Rule.PLAIN),
                new Setup("cauchy GUARDED", CAUCHY, 4, true, Rule.GUARDED),
                new Setup("huber PLAIN", HUBER, 4, true, Rule.PLAIN),
                new Setup("huber GUARDED", HUBER, 4, true, Rule.GUARDED))) {
          methods.put(setup.name(), new Graphs(setup, guess, tags, layout, calibration));
        }
        methods.values().forEach(method -> method.reset(guess, nanos));
      } else if (i > 0) {
        // A stand-in for the gyro's accelerometer: it feels a hit the wheels do not.
        truths.add(truth.toPose2d());
        odometryPoses.add(reference.getEstimatedPose());
        if (truths.size() > 2 * LOOPS_PER_STEP + 1) {
          truths.remove();
          odometryPoses.remove();
          var felt = acceleration(truths).minus(acceleration(odometryPoses)).getNorm();
          if (felt + 0.5 * random.nextGaussian() > 6) {
            hitUntil = t + 0.1;
          }
        }
        boolean hit = t < hitUntil;
        int loop = i;
        methods.values().forEach(m -> m.periodic(loop, nanos, hit, pending));
        pending.clear();
        if (i % LOOPS_PER_STEP == 0) {
          for (var method : methods.entrySet()) {
            record(name, method.getKey(), method.getValue(), t, truth, field);
          }
        }
      }

      drive.setVelocities(
          EstimatorComparison.follow(job, Math.max(t, 0), t >= 0, truth.toPose2d()));
      for (var shove : job.shoves()) {
        if (Math.abs(t - shove.time()) < LOOP / 2) {
          drive.shoveInSim(shove.fx(), shove.fy(), shove.at(), Seconds.of(0.2));
        }
      }
      var before = truth.toPose2d().getRotation();
      drive.updateSim();
      SimHooks.stepTiming(LOOP);
      field.apply(t, layout, world);
      var after = drive.truePose().orElseThrow();
      yawRate = after.toPose2d().getRotation().minus(before).getDegrees() / LOOP;
      world.update(after);
      for (var mount : believed) {
        for (var frame : frames.get(mount.name()).getAllUnreadResults()) {
          if (i < 0
              || job.blind(mount.name(), t)
              || blocked.get(mount.name()).stream().anyMatch(o -> t >= o.from() && t < o.to())) {
            continue;
          }
          // Corners smear while turning; one tag in fifty is simply wrong.
          var faults = new FrameFaults(1, 0, 1 + 0.01 * Math.abs(yawRate), badTags, 40, 0);
          pending.add(
              new EstimatorTrial.Arrival(
                  t, mount, faults.apply(frame, calibration, layout, random)));
        }
      }
    }
    drive.stopModules();
    for (var method : methods.entrySet()) {
      if (method.getValue().failures() > 0) {
        lines
            .append("threw;")
            .append(name)
            .append(';')
            .append(method.getKey())
            .append(';')
            .append(method.getValue().failures())
            .append('\n');
      }
      method.getValue().close();
    }
    world.close();
    frames.values().forEach(PhotonCamera::close);
  }

  private static Translation2d acceleration(ArrayDeque<Pose2d> poses) {
    var p = poses.toArray(Pose2d[]::new);
    double dt = LOOPS_PER_STEP * LOOP;
    return p[2 * LOOPS_PER_STEP]
        .getTranslation()
        .minus(p[LOOPS_PER_STEP].getTranslation().times(2))
        .plus(p[0].getTranslation())
        .div(dt * dt);
  }

  // The robot's place against the target: where it is less where it thinks it is, in the target's
  // own frame, and how far off it would point.
  private void record(
      String run, String name, Method method, double t, Pose3d truth, MovedField field) {
    var poses = method.step(t);
    var actualTarget = field.truePose(MovedField.RED_HUB, t).toPose2d();
    var believedTarget = MovedField.RED_HUB.centre().toPose2d();
    var actual = truth.toPose2d().relativeTo(actualTarget);
    for (int i = 0; i < 2; i++) {
      var pose = poses[i].toPose2d();
      var believed = pose.relativeTo(believedTarget);
      double miss =
          actualTarget
              .relativeTo(truth.toPose2d())
              .getTranslation()
              .getDistance(believedTarget.relativeTo(pose).getTranslation());
      lines
          .append(run)
          .append(';')
          .append(name)
          .append(i == 0 ? "" : "+target")
          .append(';')
          .append((float) t)
          .append(';')
          .append((float) (actual.getX() - believed.getX()))
          .append(';')
          .append((float) (actual.getY() - believed.getY()))
          .append(';')
          .append((float) actual.getRotation().minus(believed.getRotation()).getDegrees())
          .append(';')
          .append((float) miss)
          .append(';')
          .append((float) ErrorSummary.translationError(poses[i], truth))
          .append(';')
          .append((float) method.solveMillis())
          .append(';')
          .append(i == 1 && poses[1] == poses[0] ? 0 : 1)
          .append('\n');
    }
  }

  @Test
  void run() throws IOException {
    HAL.initialize();
    SimHooks.pauseTiming();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    log = new TelemetryTable(new DiscardTelemetryBackend());
    drive =
        new Drive(
            DriveConstants.DRIVE,
            name -> null,
            Pose2d::new,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("DriveSim"),
            Scheduler.createIndependentScheduler());
    drive.simulationStart();

    var reef = reefLayout();
    var official = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    var still = MovedField.still();
    var moved = MovedField.hub("moved", 0);
    for (double rate : new double[] {0, 0.02}) {
      badTags = rate;
      var suffix = rate == 0 ? "" : ", 2% bad tags";
      run("reef still" + suffix, new Reef(seed, false), reef, REEF_CAMERAS, still);
      run("reef moved" + suffix, new Reef(seed, false), reef, REEF_CAMERAS, moved);
      run("reef moved, tag lost" + suffix, new Reef(seed, true), reef, REEF_CAMERAS, moved);
      run("hub still" + suffix, new Shoot(seed), official, VisionConstants.VISION.cameras(), still);
      run("hub moved" + suffix, new Shoot(seed), official, VisionConstants.VISION.cameras(), moved);
    }
    var out = Path.of(System.getProperty("robust.out"));
    Files.createDirectories(out);
    Files.writeString(out.resolve("Match" + getClass().getSimpleName() + ".csv"), lines);
  }

  static class Tune101 extends MatchLog {
    Tune101() {
      super(101);
    }
  }

  static class Tune102 extends MatchLog {
    Tune102() {
      super(102);
    }
  }

  static class Tune103 extends MatchLog {
    Tune103() {
      super(103);
    }
  }

  static class Score1 extends MatchLog {
    Score1() {
      super(1);
    }
  }

  static class Score2 extends MatchLog {
    Score2() {
      super(2);
    }
  }

  static class Score3 extends MatchLog {
    Score3() {
      super(3);
    }
  }

  static class Score4 extends MatchLog {
    Score4() {
      super(4);
    }
  }

  static class Score5 extends MatchLog {
    Score5() {
      super(5);
    }
  }

  static class Score6 extends MatchLog {
    Score6() {
      super(6);
    }
  }
}
