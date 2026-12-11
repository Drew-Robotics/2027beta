// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

// Workaround for allwpilib #9558: a disable rebuilds the opmode without ending its binding scope,
// so bindings are made inside a command that close() cancels. Delete once #9793 or an equivalent
// lands and Robot can extend CommandOpModeRobot.
final class Bindings implements AutoCloseable {
  private final Command scope;

  private Bindings(Command scope) {
    this.scope = scope;
  }

  static Bindings start(String opmode, Runnable bind) {
    var scope =
        Command.noRequirements(
                coroutine -> {
                  bind.run();
                  coroutine.park();
                })
            .named(opmode + ".Bindings");
    Scheduler.getDefault().schedule(scope);
    return new Bindings(scope);
  }

  @Override
  public void close() {
    Scheduler.getDefault().cancel(scope);
  }
}
