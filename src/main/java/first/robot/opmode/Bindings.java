// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

// A binding made in an opmode's constructor is scoped to the Driver Station selection, and a
// disable closes and rebuilds the opmode without changing it, so a binding left there runs a second
// copy of the routine on the next enable. A binding made inside a command is scoped to that command
// instead, so the opmode binds inside one and cancels it on close. What those bindings start runs
// as its child. No requirements, so a disable cancels it only when a child needs a mechanism.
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
