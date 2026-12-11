// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertAll;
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

// A disable closes the opmode and rebuilds it around a selection that stayed put. The first enable
// lets the square finish, so a second start on the next enable can only come from something the
// first opmode left behind. The second is disabled in the settle, when nothing is driving and the
// scheduler's own disable cancel does not reach the routine, so only end() stops it.
@ResourceLock("timing")
class RebindAcrossDisableTest {
  private static final String OPMODE = "DrivePathCheck";
  private static final String ROUTINE = "Check.DrivePath";
  // The square is four 1.5 s legs and a 0.5 s settle.
  private static final Time PAST_THE_SQUARE = Seconds.of(8);
  private static final Time IN_THE_SETTLE = Seconds.of(6.25);
  private static final Time AFTER = Seconds.of(1);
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
  void eachEnableStartsTheRoutineOnceAndADisableEndsIt() {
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
      setEnabled(true, PAST_THE_SQUARE);
      setEnabled(false, AFTER);
      setEnabled(true, IN_THE_SETTLE);
      setEnabled(false, AFTER);
    } finally {
      robot.endCompetition();
      joinQuietly(thread);
      robot.clearOpModes();
      robot.close();
    }

    assertNull(failure.get());
    List<SchedulerEvent> routine;
    synchronized (events) {
      routine = events.stream().filter(e -> ROUTINE.equals(commandOf(e))).toList();
    }
    assertAll(
        () -> assertEquals(2, count(routine, SchedulerEvent.Scheduled.class), "starts"),
        () -> assertEquals(1, count(routine, SchedulerEvent.Completed.class), "completions"),
        () -> assertEquals(1, count(routine, SchedulerEvent.Canceled.class), "cancellations"));
  }

  private static String commandOf(SchedulerEvent event) {
    return switch (event) {
      case SchedulerEvent.Scheduled e -> e.command().name();
      case SchedulerEvent.Completed e -> e.command().name();
      case SchedulerEvent.Canceled e -> e.command().name();
      default -> "";
    };
  }

  private static long count(List<SchedulerEvent> events, Class<? extends SchedulerEvent> type) {
    return events.stream().filter(type::isInstance).count();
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

  private static void setEnabled(boolean enabled, Time hold) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(hold.in(Seconds));
  }

  private static void joinQuietly(Thread thread) {
    try {
      thread.join((long) SHUTDOWN.in(Milliseconds));
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
