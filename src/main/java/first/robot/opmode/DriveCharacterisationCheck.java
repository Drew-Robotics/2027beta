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
    description = "Straight-line ramps, wheels forward. Hold, supervised, on ground")
public class DriveCharacterisationCheck implements OpMode {
  private final Bindings bindings;

  public DriveCharacterisationCheck(Robot robot) {
    bindings = Bindings.start("DriveCharacterisationCheck", () -> bind(robot));
  }

  @Override
  public void close() {
    bindings.close();
  }

  private static void bind(Robot robot) {
    robot.driver.faceUp().whileTrue(robot.drive.driveQuasistatic(Direction.FORWARD));
    robot.driver.faceDown().whileTrue(robot.drive.driveQuasistatic(Direction.REVERSE));
    robot.driver.faceLeft().whileTrue(robot.drive.driveDynamic(Direction.FORWARD));
    robot.driver.faceRight().whileTrue(robot.drive.driveDynamic(Direction.REVERSE));
  }
}
