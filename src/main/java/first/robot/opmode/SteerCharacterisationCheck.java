// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

@Utility(
    group = "SysId",
    description = "Steer ramps on one module. Hold, supervised, on the ground")
public class SteerCharacterisationCheck implements OpMode {
  private final Bindings bindings;

  public SteerCharacterisationCheck(Robot robot) {
    bindings = Bindings.start("SteerCharacterisationCheck", () -> bind(robot));
  }

  @Override
  public void close() {
    bindings.close();
  }

  private static void bind(Robot robot) {
    robot.driver.faceUp().whileTrue(robot.drive.steerQuasistatic(Direction.FORWARD));
    robot.driver.faceDown().whileTrue(robot.drive.steerQuasistatic(Direction.REVERSE));
    robot.driver.faceLeft().whileTrue(robot.drive.steerDynamic(Direction.FORWARD));
    robot.driver.faceRight().whileTrue(robot.drive.steerDynamic(Direction.REVERSE));
  }
}
