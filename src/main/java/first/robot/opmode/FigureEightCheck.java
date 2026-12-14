// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

// The hardest thing the planner's motor model can be asked for: every wheel at its limit while
// the robot turns and translates together. The tracking error is under /Telemetry/Drive/Following,
// and a path this robot cannot follow shows there before it shows in a match.
@Utility(group = "Checks", description = "Figure eight at field centre, three spins. Needs 7 x 4 m")
public class FigureEightCheck implements OpMode {
  private static final String PATH = "FigureEight";

  private final TelemetryTable checkLog =
      TelemetryRegistry.getTable("/Check").getTable("FigureEight");
  private final Robot robot;
  private final Command routine;

  public FigureEightCheck(Robot robot) {
    this.robot = robot;
    routine = figureEight(robot);
    robot.drive.showStartAlignment(PATH);
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(routine);
  }

  @Override
  public void close() {
    robot.drive.showStartAlignment("");
  }

  private Command figureEight(Robot robot) {
    return Command.noRequirements(
            coroutine -> {
              // A completion left over from the previous run reads as this one's until this one
              // is over.
              checkLog.log("Complete", false);
              robot.placeAtStartOf(PATH);
              coroutine.await(robot.drive.followPath(PATH));
              checkLog.log("Complete", !robot.drive.lastPathTimedOut());
            })
        .named("Check.FigureEight");
  }
}
