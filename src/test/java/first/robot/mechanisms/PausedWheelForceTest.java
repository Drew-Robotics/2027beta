// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.TrajectoryLoader;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// The real drive following a path whose estimate never leaves the start, as a robot pinned there
// would report. The follower pauses, and Drive must then hand every wheel no feedforward at all.
class PausedWheelForceTest {
  private static final double LOOP = 0.005;
  private static final String PATH = "StraightAhead";
  private static final String FEEDFORWARD = "/DriveFeedforward";

  private static MockTelemetryBackend backend;
  private static Drive drive;
  private static Scheduler scheduler;
  private static double largestBeforePause;
  private static double largestWhilePaused = Double.NaN;

  @BeforeAll
  static void followWhilePinned() {
    HAL.initialize();
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    var log = new TelemetryTable(backend);
    var paths = new TrajectoryLoader(Filesystem.getDeployDirectory().toPath());
    var start = paths.get(PATH).trajectory().start().pose;

    scheduler = Scheduler.createIndependentScheduler();
    drive =
        new Drive(
            DriveConstants.DRIVE,
            paths::get,
            () -> start,
            log.getTable("Drive"),
            log.getTable("Auto"),
            log.getTable("Sim"),
            scheduler);
    drive.simulationStart();
    drive.placeInSim(start);
    scheduler.schedule(drive.followPath(PATH));

    for (int i = 0; i < Math.round(2.0 / LOOP); i++) {
      scheduler.run();
      boolean paused =
          Boolean.TRUE.equals(backend.getLastValue("/Drive/Following/Paused", Boolean.class));
      int from = backend.getActions().size();
      drive.log();
      double largest = largestFeedforward(from);
      if (paused) {
        largestWhilePaused =
            Math.max(Double.isNaN(largestWhilePaused) ? 0 : largestWhilePaused, largest);
      } else {
        largestBeforePause = Math.max(largestBeforePause, largest);
      }
      drive.updateSim();
      SimHooks.stepTiming(LOOP);
    }
  }

  private static double largestFeedforward(int from) {
    var actions = backend.getActions();
    return actions.subList(from, actions.size()).stream()
        .filter(a -> a.path().endsWith(FEEDFORWARD) && a.value() instanceof Double)
        .mapToDouble(a -> Math.abs((Double) a.value()))
        .max()
        .orElse(0);
  }

  @AfterAll
  static void close() {
    scheduler.cancelAll();
    TelemetryRegistry.setReportWarning(null);
    TelemetryRegistry.reset();
    backend.close();
    SimHooks.resumeTiming();
  }

  @Test
  void theWheelsHaveAFeedforwardWhileFollowing() {
    assertTrue(largestBeforePause > 0.1, "largest feedforward " + largestBeforePause + " V");
  }

  @Test
  void aPausedPathHandsTheWheelsNoFeedforward() {
    assertTrue(!Double.isNaN(largestWhilePaused), "the follower never paused");
    assertEquals(0, largestWhilePaused, "volts of feedforward while paused");
  }
}
