// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.DriveConstants;
import java.util.Arrays;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

// Drives the plant with every module held at one azimuth and every drive at one voltage, and keeps
// the extremes of what it did.
final class PlantRun {
  private static final int MODULES = 4;
  static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);

  final SwerveDriveSim sim;
  private final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];
  private final double[] driveVolts = new double[MODULES];
  private final double[] steerVolts = new double[MODULES];
  private SimModuleState[] state;

  double maxPitchDegrees;
  double maxRollDegrees;
  double maxHeight;
  double maxLoad;
  boolean chassisTouched;

  PlantRun(SwerveSimConfig config, Pose2d start) {
    sim = new SwerveDriveSim(config);
    sim.resetPose(start);
    state = sim.moduleStates();
    var gains = DriveConstants.onboardGains(DriveConstants.SIM_GAINS).steer();
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i] = OnboardLoopSim.position(gains.kP(), gains.kD(), gains.dFilter());
    }
  }

  // Robot-relative.
  PlantRun pointWheels(Rotation2d azimuth) {
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i].setSetpoint(
          DriveConstants.steerSetpoint(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), azimuth));
    }
    return run(0, 1);
  }

  PlantRun run(double volts, double seconds) {
    Arrays.fill(driveVolts, volts);
    int steps = (int) Math.round(seconds / SUB_STEP);
    for (int step = 0; step < steps; step++) {
      step();
    }
    return this;
  }

  void step() {
    double rail = sim.batteryVoltage().in(Volts);
    for (int i = 0; i < MODULES; i++) {
      steerVolts[i] =
          steerLoops[i].calculate(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), SUB_STEP, rail);
    }
    state = sim.update(driveVolts, steerVolts, SUB_STEP);
    var attitude = sim.trueAttitude();
    maxPitchDegrees = Math.max(maxPitchDegrees, Math.abs(Math.toDegrees(attitude.getY())));
    maxRollDegrees = Math.max(maxRollDegrees, Math.abs(Math.toDegrees(attitude.getX())));
    maxHeight = Math.max(maxHeight, sim.truePose3d().getZ());
    for (double load : sim.wheelLoads()) {
      maxLoad = Math.max(maxLoad, load);
    }
  }

  // Checked once per call, not per sub-step: it is a field query.
  PlantRun watchChassis(double volts, double seconds) {
    Arrays.fill(driveVolts, volts);
    int steps = (int) Math.round(seconds / SUB_STEP);
    for (int step = 0; step < steps; step++) {
      step();
      chassisTouched |= step % 5 == 0 && sim.chassisTouchesField();
    }
    return this;
  }

  SimModuleState[] state() {
    return state;
  }
}
