// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import first.robot.vision.VisionConstants;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

// The real Robot's simulationPeriodic, whose order decides which instant a frame shows. Each solve
// is set against the true pose at its capture time, and the gap along the motion, over the speed,
// is how far ahead in time the frame was. The median, because the cameras' corner noise stays on.
@ResourceLock("timing")
class SimCaptureTimeTest {
  private static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  private static final double TOLERANCE = 0.3 * LOOP;
  private static final double SPEED = 2.0;
  private static final double YAW_RATE = Math.PI / 2;
  private static final double SPIN_UP = 0.4;
  private static final int MIN_FRAMES = 20;

  private record Eye(PhotonCamera camera, PhotonPoseEstimator poses) {}

  private record Solve(double capture, double arrival, Pose3d pose) {}

  private static Robot robot;
  private static final List<Eye> EYES = new ArrayList<>();

  @BeforeAll
  static void buildRobot() {
    HAL.initialize();
    SimHooks.pauseTiming();
    robot = new Robot();
    robot.simulationStart();
    var layout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    for (var mount : VisionConstants.VISION.cameras()) {
      EYES.add(
          new Eye(
              new PhotonCamera(mount.name()),
              new PhotonPoseEstimator(layout, mount.robotToCamera())));
    }
  }

  @AfterAll
  static void close() {
    EYES.forEach(eye -> eye.camera().close());
    robot.close();
    SimHooks.resumeTiming();
  }

  @Test
  void aFrameShowsWhereTheRobotWasAtItsCaptureWhileDriving() {
    var leads =
        leads(
            new Pose2d(2.2, -0.18, Rotation2d.PI),
            new ChassisVelocities(SPEED, 0, 0),
            1.5,
            (solve, truth, later) -> {
              var gap = solve.getTranslation().minus(truth.getTranslation()).toTranslation2d();
              var moved = later.getTranslation().minus(truth.getTranslation()).toTranslation2d();
              return LOOP * gap.dot(moved) / moved.getSquaredNorm();
            });
    assertNoLead(leads);
  }

  @Test
  void aFrameShowsWhereTheRobotWasAtItsCaptureWhileTurning() {
    var leads =
        leads(
            new Pose2d(0, 0, Rotation2d.fromDegrees(120)),
            new ChassisVelocities(0, 0, YAW_RATE),
            1.5,
            (solve, truth, later) -> {
              var heading = truth.toPose2d().getRotation();
              double gap = solve.toPose2d().getRotation().minus(heading).getRadians();
              double turned = later.toPose2d().getRotation().minus(heading).getRadians();
              return LOOP * gap / turned;
            });
    assertNoLead(leads);
  }

  @FunctionalInterface
  private interface Lead {
    double seconds(Pose3d solve, Pose3d truth, Pose3d loopLater);
  }

  private static List<Double> leads(
      Pose2d start, ChassisVelocities velocities, double seconds, Lead lead) {
    TimeInterpolatableBuffer<Pose3d> truth = TimeInterpolatableBuffer.createBuffer(10);
    var solves = new ArrayList<Solve>();
    robot.poseEstimator.resetPose(start);
    robot.drive.placeInSim(start);
    double began = Timer.getMonotonicTimestamp();
    for (int i = 0; i < Math.round(seconds / LOOP); i++) {
      double now = Timer.getMonotonicTimestamp();
      truth.addSample(now, robot.drive.truePose().orElseThrow());
      for (var eye : EYES) {
        for (var frame : eye.camera().getAllUnreadResults()) {
          eye.poses()
              .estimateCoprocMultiTagPose(frame)
              .ifPresent(p -> solves.add(new Solve(p.timestampSeconds, now, p.estimatedPose)));
        }
      }
      robot.robotPeriodic();
      robot.drive.setVelocities(velocities);
      robot.simulationPeriodic();
      SimHooks.stepTiming(LOOP);
    }

    var leads = new ArrayList<Double>();
    for (var solve : solves) {
      assertTrue(solve.capture() <= solve.arrival(), "captured in the future: " + solve);
      if (solve.capture() > began + SPIN_UP) {
        leads.add(
            lead.seconds(
                solve.pose(),
                truth.getSample(solve.capture()).orElseThrow(),
                truth.getSample(solve.capture() + LOOP).orElseThrow()));
      }
    }
    return leads;
  }

  private static void assertNoLead(List<Double> leads) {
    assertTrue(leads.size() >= MIN_FRAMES, "only " + leads.size() + " frames");
    double median = leads.stream().sorted().toList().get(leads.size() / 2);
    System.out.printf("median lead %.2f ms over %d frames%n", median * 1e3, leads.size());
    assertEquals(0, median, TOLERANCE, "median lead in seconds over " + leads.size() + " frames");
  }
}
