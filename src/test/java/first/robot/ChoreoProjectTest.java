// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Volts;

import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;

// The planner solves for the robot its project file describes, and the paths are only followable
// if that is this robot. Every number the two share is written once in DriveConstants and
// checked here, so changing one without the other is a red build rather than a slow auto.
class ChoreoProjectTest {
  private static final Path PROJECT = Path.of("src", "main", "deploy", "choreo", "2027beta.chor");
  private static final double RELATIVE = 1e-6;

  private final DCMotor motor = DCMotor.getNeoVortex(1);

  @Test
  void theChassisIsTheOneInDriveConstants() throws IOException {
    var config = config();

    assertValue(DriveConstants.ROBOT_MASS.in(Kilograms), config, "mass");
    assertValue(DriveConstants.ROBOT_INERTIA.in(KilogramSquareMeters), config, "inertia");
    assertValue(DriveConstants.DRIVE_REDUCTION, config, "gearing");
    assertValue(DriveConstants.WHEEL_RADIUS.in(Meters), config, "radius");
    assertValue(DriveConstants.WHEELBASE.in(Meters) / 2, map(config, "frontLeft"), "x");
    assertValue(DriveConstants.TRACK_WIDTH.in(Meters) / 2, map(config, "frontLeft"), "y");
    assertValue(-DriveConstants.WHEELBASE.in(Meters) / 2, map(config, "backLeft"), "x");
    assertValue(DriveConstants.TRACK_WIDTH.in(Meters) / 2, map(config, "backLeft"), "y");
  }

  // Nameplate, not derated: the motor model below is what keeps the plan inside what the motor
  // can do, and a derated limit on top of it would be counted twice.
  @Test
  void theMotorLimitsAreTheNameplateAtTheCurrentLimit() throws IOException {
    var config = config();

    assertValue(motor.freeSpeed, config, "vmax");
    assertValue(motor.Kt * DriveConstants.DRIVE_CURRENT_LIMIT.in(Amps), config, "tmax");
  }

  @Test
  void theMotorModelIsTheOneTheSimulationRuns() throws IOException {
    var model = map(config(), "motorModel");
    double radius = DriveConstants.WHEEL_RADIUS.in(Meters);

    assertNumber(motor.Kt, model, "kt");
    assertNumber(motor.Kv, model, "kv");
    assertNumber(motor.R, model, "windingResistance");
    assertNumber(
        DriveConstants.DRIVE_ROLLING_RESISTANCE.in(NewtonMeters) / radius, model, "rollingForce");
    assertNumber(DriveConstants.DRIVE_INERTIA.in(KilogramSquareMeters), model, "driveInertia");
    // WPILib's BatterySim defaults, which are what the simulated pack is.
    assertNumber(DriveConstants.NOMINAL_VOLTAGE.in(Volts), model, "batteryVoltage");
    assertNumber(0.02, model, "batteryResistance");
  }

  @SuppressWarnings("unchecked")
  private static Map<String, Object> config() throws IOException {
    var project =
        (Map<String, Object>)
            Jsonb.instance().type(Object.class).fromJson(Files.readString(PROJECT));
    return map(project, "config");
  }

  @SuppressWarnings("unchecked")
  private static Map<String, Object> map(Map<String, Object> parent, String key) {
    return (Map<String, Object>) parent.get(key);
  }

  // A Choreo expression: the text a person typed and the SI value it evaluated to.
  private static void assertValue(double expected, Map<String, Object> parent, String key) {
    assertNumber(expected, map(parent, key), "val", key);
  }

  private static void assertNumber(double expected, Map<String, Object> parent, String key) {
    assertNumber(expected, parent, key, key);
  }

  private static void assertNumber(
      double expected, Map<String, Object> parent, String key, String name) {
    assertEquals(
        expected, ((Number) parent.get(key)).doubleValue(), Math.abs(expected) * RELATIVE, name);
  }
}
