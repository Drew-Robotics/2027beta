// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.units.measure.Time;

// A disable closes the opmode and rebuilds it around a selection that stayed put, so the binding
// scope keyed on the selection never ends. If close() does not take the first opmode's binding
// back, the second enable starts the routine twice. The routine is left to finish before each
// disable: one still running when the robot disables is cancelled with its whole ancestry, which
// would take the binding with it and hide a close() that does nothing.
@ResourceLock("timing")
class RebindAcrossDisableTest {
  private static final String OPMODE = "DrivePathCheck";
  private static final String ROUTINE = "Check.DrivePath";
  // Longer than the square, which is four 1.5 s legs and a 0.5 s settle.
  private static final Time HOLD = Seconds.of(8);
  private static final Time SHUTDOWN = Seconds.of(5);

  @BeforeEach
  void setUp() {
    HAL.initialize();
    SimHooks.pauseTiming();
    SimHooks.setProgramStarted(false);
    DriverStationSim.resetData();
  }

  @AfterEach
  void tearDown() {
    SimHooks.resumeTiming();
  }

  @Test
  void eachEnableStartsTheRoutineOnce() {
    List<SchedulerEvent> events = Collections.synchronizedList(new ArrayList<>());
    Scheduler.getDefault().addEventListener(events::add);

    var failure = new AtomicReference<Throwable>();
    var robot = new Robot();
    var thread = new Thread(robot::startCompetition);
    thread.setUncaughtExceptionHandler((t, e) -> failure.set(e));
    try {
      thread.start();
      SimHooks.waitForProgramStart();
      DriverStationSim.setDsAttached(true);
      DriverStationSim.notifyNewData();

      select();
      setEnabled(true);
      setEnabled(false);
      setEnabled(true);
      setEnabled(false);
    } finally {
      robot.endCompetition();
      joinQuietly(thread);
      robot.clearOpModes();
      robot.close();
    }

    assertNull(failure.get());
    long starts;
    synchronized (events) {
      starts =
          events.stream()
              .filter(
                  e ->
                      e instanceof SchedulerEvent.Scheduled s && ROUTINE.equals(s.command().name()))
              .count();
    }
    assertEquals(2, starts, "two enables should start " + ROUTINE + " twice");
  }

  private static void select() {
    var options = DriverStationSim.getOpModeOptions();
    var option = Arrays.stream(options).filter(o -> OPMODE.equals(o.name)).findFirst().orElse(null);
    assertNotNull(option, "no opmode named " + OPMODE);
    DriverStationSim.setRobotMode(option.getMode());
    DriverStationSim.setOpMode(option.id);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(Constants.LOOP_PERIOD.in(Seconds));
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(HOLD.in(Seconds));
  }

  private static void joinQuietly(Thread thread) {
    try {
      thread.join((long) SHUTDOWN.in(Milliseconds));
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
