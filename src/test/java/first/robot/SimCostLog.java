// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import first.robot.sim.SwerveDriveSim;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

// A tool, not a gate: prints what the plant costs per robot loop with the whole field loaded, for
// ADR 0016's budget of 0.5 ms in each 5 ms loop on the bench Pi. Run with ./gradlew simCost.
class SimCostLog {
  private static final int MODULES = 4;
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS =
      (int) Math.round(Constants.LOOP_PERIOD.in(Seconds) / SUB_STEP);
  private static final int WARMUP = 20_000;
  private static final int MEASURED = 40_000;

  @Test
  void printTheCostOfOneLoop() {
    long loadStart = System.nanoTime();
    var field =
        CollisionModelFile.read(Path.of("src/main/deploy").resolve(FieldConstants.COLLISION_MODEL));
    var sim = new SwerveDriveSim(DriveConstants.simConfig().withField(field));
    double loadMillis = (System.nanoTime() - loadStart) / 1e6;
    sim.resetPose(new Pose2d(-6, 0, Rotation2d.ZERO));

    var drive = new double[MODULES];
    var steer = new double[MODULES];
    var nanos = new long[MEASURED];
    for (int loop = 0; loop < WARMUP + MEASURED; loop++) {
      double t = loop * SUB_STEPS * SUB_STEP;
      // Wandering, so the wheels sweep new ground and the modules turn.
      Arrays.fill(drive, 6 * Math.sin(t * 0.7));
      Arrays.fill(steer, 1.5 * Math.sin(t * 2.3));
      long start = System.nanoTime();
      for (int step = 0; step < SUB_STEPS; step++) {
        sim.update(drive, steer, SUB_STEP);
      }
      if (loop >= WARMUP) {
        nanos[loop - WARMUP] = System.nanoTime() - start;
      }
    }
    Arrays.sort(nanos);
    System.out.printf(
        "Sim cost, %d field shapes, per %d-sub-step loop: p50 %.1f us, p99 %.1f us, p99.9 %.1f us,"
            + " max %.1f us over %d loops; field load %.0f ms%n",
        field.shapes().size(),
        SUB_STEPS,
        nanos[MEASURED / 2] / 1e3,
        nanos[(int) (MEASURED * 0.99)] / 1e3,
        nanos[(int) (MEASURED * 0.999)] / 1e3,
        nanos[MEASURED - 1] / 1e3,
        MEASURED,
        loadMillis);
  }
}
