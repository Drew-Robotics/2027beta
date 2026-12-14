// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import first.robot.FieldConstants;
import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Distance;

@Autonomous(
    group = "Competition",
    description = "Follows the SweepLeft path, drawn left; Mirrored sweeps right")
public class SweepLeftAuto implements OpMode {
  private static final String ROUTINE = "SweepLeftAuto";
  private static final String PATH = "SweepLeft";

  // Where along the path the zone starts. A pose says it and the clock does not: a robot running
  // 300 ms late crosses the same line, and a time marker fires 300 ms short of it. Read off the
  // path in Choreo, so it is compared in Choreo's frame, where the path runs toward +x.
  private static final Distance ZONE_LINE = Meters.of(4);

  private final TelemetryTable autoLog = TelemetryRegistry.getTable("/Auto");
  private final Command routine;

  private final Robot robot;

  public SweepLeftAuto(Robot robot) {
    this.robot = robot;
    routine = sweepLeft(robot);
    // Selecting the auto is what puts its module angles on the dashboard, before the enable.
    robot.drive.showStartAlignment(PATH);
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }

  // A disable cancels the routine only if it is awaiting something that needs the drive at that
  // moment, and the next enable builds a new opmode that starts its own.
  @Override
  public void end() {
    Scheduler.getDefault().cancel(routine);
  }

  @Override
  public void close() {
    robot.drive.showStartAlignment("");
  }

  // Made inside the routine, so the binding is scoped to it and goes when it does.
  private void bindZoneEntry(Robot robot) {
    // Measured against the path as it was drawn, so the line is in the same place on both
    // alliances and on both sides. Compared raw on red, the trigger is true on the first loop
    // rather than at the zone.
    var pastZoneLine =
        new Trigger(
            () ->
                FieldConstants.toChoreo(
                            FieldConstants.toAuthoredPathFrame(
                                robot.poseEstimator.getEstimatedPose()))
                        .getX()
                    >= ZONE_LINE.in(Meters));
    // Past the line is not across it, and only across it is a zone entry. onTrue counts a trigger
    // built already past as an edge and risingEdge() does not; see the house style, §11. This
    // needs resetPose to have seeded the robot behind the line first, which the SweepLeft path
    // does — one authored starting past it would log no entry at all.
    pastZoneLine.risingEdge().onTrue(markZoneEntry(robot));
  }

  private Command markZoneEntry(Robot robot) {
    return Command.noRequirements(
            coroutine ->
                autoLog.log("ZoneEntry", robot.poseEstimator.getEstimatedPose(), Pose2d.struct))
        .named("Auto.MarkZoneEntry");
  }

  private Command sweepLeft(Robot robot) {
    return Command.noRequirements(
            coroutine -> {
              autoLog.log("RoutineName", ROUTINE);
              // A completion left over from the previous run reads as this one's until this one
              // is over.
              autoLog.log("Complete", false);

              robot.placeAtStartOf(PATH);
              bindZoneEntry(robot);

              coroutine.fork(elapsed());
              coroutine.await(robot.drive.followPath(PATH));

              // followPath comes back the same way whether the path finished or ran out its
              // timeout, so this has to ask which it was rather than assume.
              autoLog.log("Complete", !robot.drive.lastPathTimedOut());
            })
        .named("Auto.SweepLeft");
  }

  private Command elapsed() {
    return Command.noRequirements(
            coroutine -> {
              var timer = Timer.createStarted();
              while (true) {
                autoLog.log("TimeElapsed", Seconds.of(timer.get()));
                coroutine.yield();
              }
            })
        .named("Auto.TimeElapsed");
  }
}
