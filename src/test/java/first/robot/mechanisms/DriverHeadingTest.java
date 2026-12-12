// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// A robot whose true field heading the test knows, carrying a gyro that reads zero wherever it was
// switched on. Each case asks which way the robot really goes when the driver pushes forwards.
class DriverHeadingTest {
  // The stick's forward is -Y.
  private static final double FORWARD = -1;
  private static final boolean RED = true;
  private static final boolean BLUE = false;

  // +X is the blue wall, so these are the two ways to face away from a driver.
  private static final Rotation2d TOWARD_RED_WALL = Rotation2d.PI;
  private static final Rotation2d TOWARD_BLUE_WALL = Rotation2d.ZERO;

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          DriveConstants.DRIVE.frontLeft().location(),
          DriveConstants.DRIVE.frontRight().location(),
          DriveConstants.DRIVE.backLeft().location(),
          DriveConstants.DRIVE.backRight().location());

  private MockTelemetryBackend backend;
  private PoseEstimator estimator;
  private Rotation2d headingAtPowerOn;
  private Rotation2d trueHeading;

  @BeforeEach
  void registerUnits() {
    // RobotBase's constructor is what registers this handler, and no Tier 1 test builds one.
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    backend = new MockTelemetryBackend();
  }

  @AfterEach
  void clearRegistry() {
    TelemetryRegistry.reset();
    backend.close();
  }

  @Test
  void aBlueDriverPushingForwardsOnAFreshlyBootedRobotDrivesAwayFromTheBlueWall() {
    switchOnFacing(TOWARD_RED_WALL);

    assertTrue(stickForward(BLUE).vx < 0, "drove " + stickForward(BLUE) + " for a blue driver");
  }

  @Test
  void aRedDriverPushingForwardsOnAFreshlyBootedRobotDrivesAwayFromTheRedWall() {
    switchOnFacing(TOWARD_BLUE_WALL);

    assertTrue(stickForward(RED).vx > 0, "drove " + stickForward(RED) + " for a red driver");
  }

  // At home the robot boots before anyone picks an alliance, and the Driver Station is how the
  // team says which wall it was switched on facing away from. Until then it drives as blue.
  @Test
  void anAllianceSetAfterBootTurnsTheAssumptionWithIt() {
    switchOnFacing(TOWARD_BLUE_WALL);
    assertTrue(stickForward(BLUE).vx > 0, "a robot booted with no alliance did not assume blue");

    assertTrue(
        stickForward(RED).vx > 0, "drove " + stickForward(RED) + " once the alliance was red");
  }

  private void switchOnFacing(Rotation2d heading) {
    headingAtPowerOn = heading;
    trueHeading = heading;
    estimator =
        new PoseEstimator(
            kinematics, gyro(), stationary(), Pose2d.ZERO, new TelemetryTable(backend));
  }

  private Rotation3d gyro() {
    return new Rotation3d(trueHeading.minus(headingAtPowerOn));
  }

  private static SwerveModulePosition[] stationary() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }

  // Where the robot really goes, in the field frame, for the stick teleop is reading.
  private ChassisVelocities stickForward(boolean onRed) {
    return Drive.driverVelocities(FORWARD, 0, 0, onRed)
        .toRobotRelative(estimator.driverHeading(onRed))
        .toFieldRelative(trueHeading);
  }
}
