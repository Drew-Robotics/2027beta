// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

// Held rather than pressed: the estimate is only worth reading after a full turn of the robot, and
// how long that takes is a property of the carpet. The operator watches the number settle and
// lets go.
@Utility(
    group = "SysId",
    description = "Spins to measure wheel radius. Hold until the estimate settles")
public class WheelRadiusCheck implements OpMode {
  private final Bindings bindings;

  public WheelRadiusCheck(Robot robot) {
    bindings = Bindings.start("WheelRadiusCheck", () -> bind(robot));
  }

  @Override
  public void close() {
    bindings.close();
  }

  private static void bind(Robot robot) {
    robot.driver.leftBumper().whileTrue(robot.drive.measureWheelRadius(Direction.FORWARD));
    robot.driver.rightBumper().whileTrue(robot.drive.measureWheelRadius(Direction.REVERSE));
  }
}
