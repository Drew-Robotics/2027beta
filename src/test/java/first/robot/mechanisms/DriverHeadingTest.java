// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.DriveConstants;
import first.robot.PoseEstimator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.system.Timer;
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

  // An auto that starts with the robot's front to its own driver, then a teleop that has to drive
  // it the right way anyway.
  @Test
  void aPoseSeededFacingTheDriverCarriesIntoTeleop() {
    switchOnFacing(TOWARD_BLUE_WALL);
    estimator.resetPose(new Pose2d(3, 1, TOWARD_BLUE_WALL));
    turnTo(Rotation2d.fromDegrees(-120));

    assertTrue(stickForward(BLUE).vx < 0, "drove " + stickForward(BLUE) + " after the seed");
    assertEquals(0, stickForward(BLUE).vy, 1e-9);
  }

  // Each run of an auto seeds again, and the second seed must win over the first.
  @Test
  void aSecondSeedReplacesTheFirst() {
    switchOnFacing(TOWARD_RED_WALL);
    estimator.resetPose(new Pose2d(3, 1, TOWARD_RED_WALL));
    turnTo(Rotation2d.fromDegrees(90));
    estimator.resetPose(new Pose2d(3, 1, Rotation2d.fromDegrees(90)));
    turnTo(Rotation2d.fromDegrees(-30));

    assertTrue(stickForward(RED).vx > 0, "drove " + stickForward(RED) + " after a second seed");
    assertEquals(0, stickForward(RED).vy, 1e-9);
  }

  // The driver points the robot away from themselves and presses the button, whatever the gyro
  // has been through.
  @Test
  void aBlueRezeroAfterTheGyroHasTurnedMakesTheRobotsFrontForwards() {
    switchOnFacing(Rotation2d.fromDegrees(40));
    turnTo(TOWARD_RED_WALL);
    estimator.rezeroDriverHeading(BLUE);
    turnTo(Rotation2d.fromDegrees(150));

    assertTrue(stickForward(BLUE).vx < 0, "drove " + stickForward(BLUE) + " after a rezero");
    assertEquals(0, stickForward(BLUE).vy, 1e-9);
  }

  @Test
  void aRedRezeroAfterTheGyroHasTurnedMakesTheRobotsFrontForwards() {
    switchOnFacing(Rotation2d.fromDegrees(-75));
    turnTo(TOWARD_BLUE_WALL);
    estimator.rezeroDriverHeading(RED);
    turnTo(Rotation2d.fromDegrees(-30));

    assertTrue(stickForward(RED).vx > 0, "drove " + stickForward(RED) + " after a rezero");
    assertEquals(0, stickForward(RED).vy, 1e-9);
  }

  // The estimate is allowed to jump when a camera disagrees with it; the driver's forward is not.
  @Test
  void aVisionUpdateLeavesTheDriversHeadingAlone() {
    switchOnFacing(TOWARD_RED_WALL);
    estimator.resetPose(new Pose2d(3, 1, TOWARD_RED_WALL));
    turnTo(TOWARD_RED_WALL);
    double captured = Timer.getMonotonicTimestamp();
    turnTo(TOWARD_RED_WALL);
    var before = estimator.driverHeading(BLUE);

    estimator.visionUpdate(
        new Pose3d(new Pose2d(3, 1, Rotation2d.fromDegrees(150))),
        captured,
        VecBuilder.fill(0.01, 0.01, 0.01, 0.01));

    assertTrue(
        Math.abs(estimator.getEstimatedPose().getRotation().minus(TOWARD_RED_WALL).getDegrees())
            > 10,
        "the estimate ignored the measurement: " + estimator.getEstimatedPose());
    assertEquals(before.getDegrees(), estimator.driverHeading(BLUE).getDegrees(), 1e-9);
  }

  // The hold keeps gyro yaw, so pressing start mid-hold moves the driver's forward but must not
  // turn the robot to a heading that only exists in the new frame.
  @Test
  void aRezeroDuringAHoldLeavesItsTurnAlone() {
    switchOnFacing(TOWARD_RED_WALL);
    var hold = new HeadingHold();
    holdingCommand(hold, 0);
    turnTo(TOWARD_RED_WALL.plus(Rotation2d.fromDegrees(3)));
    double before = holdingCommand(hold, 0.01).omega;

    estimator.rezeroDriverHeading(BLUE);
    double after = holdingCommand(hold, 0.02).omega;

    assertTrue(before < 0, "the hold did not turn back a robot pushed CCW: " + before);
    assertEquals(before, after, 1e-9);
  }

  @Test
  void aSeedDuringAHoldLeavesItsTurnAlone() {
    switchOnFacing(TOWARD_RED_WALL);
    var hold = new HeadingHold();
    holdingCommand(hold, 0);
    turnTo(TOWARD_RED_WALL.plus(Rotation2d.fromDegrees(-3)));
    double before = holdingCommand(hold, 0.01).omega;

    estimator.resetPose(new Pose2d(3, 1, Rotation2d.fromDegrees(60)));
    double after = holdingCommand(hold, 0.02).omega;

    assertTrue(before > 0, "the hold did not turn back a robot pushed CW: " + before);
    assertEquals(before, after, 1e-9);
  }

  // Robot-relative, with the stick pushed forwards and the right stick released.
  private ChassisVelocities holdingCommand(HeadingHold hold, double now) {
    return Drive.teleopVelocities(
        hold,
        Drive.driverVelocities(FORWARD, 0, 0, BLUE),
        gyro().toRotation2d(),
        0,
        estimator.driverHeading(BLUE),
        now);
  }

  private void switchOnFacing(Rotation2d heading) {
    headingAtPowerOn = heading;
    trueHeading = heading;
    estimator =
        new PoseEstimator(
            kinematics, gyro(), stationary(), Pose2d.ZERO, new TelemetryTable(backend));
  }

  private void turnTo(Rotation2d heading) {
    trueHeading = heading;
    estimator.odometryUpdate(gyro(), stationary());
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
