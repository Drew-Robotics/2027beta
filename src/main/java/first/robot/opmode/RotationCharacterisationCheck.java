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
    description = "Rotation ramps on the spot. Hold, supervised, on the ground")
public class RotationCharacterisationCheck implements OpMode {
  private final Bindings bindings;

  public RotationCharacterisationCheck(Robot robot) {
    bindings = Bindings.start("RotationCharacterisationCheck", () -> bind(robot));
  }

  @Override
  public void close() {
    bindings.close();
  }

  private static void bind(Robot robot) {
    robot.driver.faceUp().whileTrue(robot.drive.rotationQuasistatic(Direction.FORWARD));
    robot.driver.faceDown().whileTrue(robot.drive.rotationQuasistatic(Direction.REVERSE));
    robot.driver.faceLeft().whileTrue(robot.drive.rotationDynamic(Direction.FORWARD));
    robot.driver.faceRight().whileTrue(robot.drive.rotationDynamic(Direction.REVERSE));
  }
}
