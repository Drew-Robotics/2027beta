// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.FieldConstants;
import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class DefaultTeleop implements OpMode {
  private final Bindings bindings;

  public DefaultTeleop(Robot robot) {
    robot.drive.setDefaultCommand(robot.drive.driverControl(robot.driver, robot::driverHeading));
    bindings = Bindings.start("DefaultTeleop", () -> bind(robot));
  }

  @Override
  public void close() {
    bindings.close();
  }

  private static void bind(Robot robot) {
    robot.driver.start().onTrue(rezeroDriverHeading(robot));
  }

  // No requirements, so pressing it does not interrupt the driving it corrects.
  private static Command rezeroDriverHeading(Robot robot) {
    return Command.noRequirements(
            coroutine -> robot.poseEstimator.rezeroDriverHeading(FieldConstants.onRed()))
        .named("Teleop.RezeroDriverHeading");
  }
}
