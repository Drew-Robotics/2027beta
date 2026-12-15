// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.junit.jupiter.api.extension.BeforeAllCallback;
import org.junit.jupiter.api.extension.ExtensionContext;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

// Autodetected for every test class. Without a backend each tunable warns on creation; a test that
// builds a RobotBase replaces this one with NetworkTables, as the robot does.
public class TestTunables implements BeforeAllCallback {
  @Override
  public void beforeAll(ExtensionContext context) {
    TunableRegistry.registerBackend("", new MockTunableBackend());
  }
}
