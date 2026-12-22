// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.sim.SparkAnalogSensorSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import first.robot.DriveConstants;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryTable;

// One real module on the simulated SPARK, with the analog written by hand.
class SteerSeedTest {
  private static final double CLEAR_VOLTS = 2;
  private static final double AMBIGUOUS_VOLTS = 0.05;
  private static final double TOLERANCE_ROTATIONS = 1e-4;

  private static MockTelemetryBackend backend;
  private static SwerveModule module;
  private static SparkAnalogSensorSim sensor;
  private static SparkRelativeEncoderSim encoder;

  @BeforeAll
  static void build() {
    HAL.initialize();
    SimHooks.pauseTiming();
    backend = new MockTelemetryBackend();
    module =
        new SwerveModule(
            DriveConstants.DRIVE.frontLeft(),
            DriveConstants.gains(),
            new TelemetryTable(backend).getTable("Module"));
    sensor = new SparkAnalogSensorSim(module.getSteerMotor());
    encoder = new SparkRelativeEncoderSim(module.getSteerMotor());
  }

  @AfterAll
  static void close() {
    backend.close();
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @Test
  void aClearReadingSeedsTheModule() {
    seedAt(CLEAR_VOLTS);

    assertAngle(CLEAR_VOLTS);
    assertFalse(module.isSteerSeedAmbiguous());
  }

  @Test
  void anAmbiguousReadingDoesNotReplaceAGoodSeed() {
    seedAt(CLEAR_VOLTS);
    seedAt(AMBIGUOUS_VOLTS);

    assertAngle(CLEAR_VOLTS);
    assertFalse(module.isSteerSeedAmbiguous());
  }

  @Test
  void anAmbiguousReadingIsUsedUntilAClearOneArrives() {
    sensor.setPosition(AMBIGUOUS_VOLTS);
    module.seedSteerFromAbsolute();

    assertAngle(AMBIGUOUS_VOLTS);
    assertTrue(module.isSteerSeedAmbiguous());

    seedAt(CLEAR_VOLTS);

    assertAngle(CLEAR_VOLTS);
    assertFalse(module.isSteerSeedAmbiguous());
  }

  @Test
  void theTopOfTheRangeSeeds() {
    seedAt(CLEAR_VOLTS);
    seedAt(4.98);

    assertAngle(4.98);
  }

  private static void seedAt(double volts) {
    sensor.setPosition(volts);
    encoder.setVelocity(0);
    SimHooks.stepTiming(DriveConstants.STEER_SEED_PERIOD.in(Seconds) + 0.01);
    module.updateSteerSeed();
  }

  private static void assertAngle(double volts) {
    double expected =
        volts / DriveConstants.STEER_SENSOR_SPAN.in(Volts)
            - DriveConstants.DRIVE.frontLeft().steerZeroOffset().in(Rotations);
    assertEquals(
        0,
        module.getAngle().minus(Rotation2d.fromRotations(expected)).getRotations(),
        TOLERANCE_ROTATIONS);
  }
}
