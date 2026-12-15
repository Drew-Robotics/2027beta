// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.sim.OnboardLoopSim;
import first.robot.sim.SimModuleState;
import first.robot.sim.SwerveDriveSim;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.internal.UnitTelemetry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Measure;

// One scripted run on the 2026 field at the robot's own 0.20 m centre of mass, made once: a launch
// and a stop at full voltage, then a drive into the corner of the hub with one side of the bumper.
// Both estimators see the same wheels and gyro, with no vision, and only one leaves slipping
// wheels out. The plant is deterministic, so there is no seed to fix.
class SlipDetectionSimTest {
  private static final int MODULES = 4;
  private static final double LOOP = Constants.LOOP_PERIOD.in(Seconds);
  private static final double SUB_STEP = DriveConstants.CONTROLLER_PERIOD.in(Seconds);
  private static final int SUB_STEPS = (int) Math.round(LOOP / SUB_STEP);
  // The odometry cycle reads the wheels the plant left at the end of the loop before it.
  private static final int ALIGNMENT_CYCLES = 2;
  // Off the hub's centreline by most of a bumper, so one corner meets its face.
  private static final Pose2d START = new Pose2d(0.5, 0.75, Rotation2d.ZERO);

  @TempDir static Path logDir;

  private static SwerveDriveSim sim;
  private static SwerveDriveKinematics kinematics;
  private static final OnboardLoopSim[] steerLoops = new OnboardLoopSim[MODULES];
  private static final double[] driveVolts = new double[MODULES];
  private static SimModuleState[] state;
  private static double now;

  private static MockTelemetryBackend backend;
  private static DataLogWriter dataLog;
  private static Path logFile;
  private static PoseEstimator rejecting;
  private static PoseEstimator plain;

  private static final List<boolean[]> slipped = new ArrayList<>();
  private static final List<boolean[]> flagged = new ArrayList<>();
  private static double rejectingError;
  private static double plainError;
  private static double maxYawRate;

  @BeforeAll
  static void driveTheScript() throws IOException {
    TelemetryRegistry.registerTypeHandler(
        Measure.class, (table, name, value) -> UnitTelemetry.log(table, name, value));
    TelemetryRegistry.setReportWarning((path, message) -> {});
    backend = new MockTelemetryBackend();
    logFile = logDir.resolve("slip.wpilog");
    dataLog = new DataLogWriter(logFile.toString());
    var log =
        new TelemetryTable(
            new MultiTelemetryBackend(backend, new DataLogTelemetryBackend(dataLog, "")));

    var config =
        DriveConstants.simConfig()
            .withField(
                CollisionModelFile.read(
                    Path.of("src/main/deploy").resolve(FieldConstants.COLLISION_MODEL)));
    assertEquals(0.20, config.chassis().centreOfMassHeight().in(Meters), 1e-9);
    sim = new SwerveDriveSim(config);
    sim.resetPose(START);
    state = sim.moduleStates();
    kinematics = new SwerveDriveKinematics(config.moduleLocations());
    var gains = DriveConstants.onboardGains(DriveConstants.SIM_GAINS).steer();
    for (int i = 0; i < MODULES; i++) {
      steerLoops[i] = OnboardLoopSim.position(gains.kP(), gains.kD(), gains.dFilter());
      steerLoops[i].setSetpoint(
          DriveConstants.steerSetpoint(
              DriveConstants.steerMotorRotations(state[i].azimuthRotations()), Rotation2d.ZERO));
    }

    rejecting =
        new PoseEstimator(
            kinematics,
            gyroHeading(),
            modulePositions(),
            START,
            log.getTable("Rejecting"),
            () -> now,
            true);
    plain =
        new PoseEstimator(
            kinematics,
            gyroHeading(),
            modulePositions(),
            START,
            log.getTable("Plain"),
            () -> now,
            false);

    run(0, 0.5);
    // Braking moves the load forward, and the back wheels lock.
    run(12, 0.4);
    run(-12, 0.4);
    run(0, 0.5);
    // Into the hub's corner, which turns the robot under wheels still driving straight.
    run(12, 1.5);
    run(0, 0.5);
    dataLog.close();

    var truth = sim.truePose().toPose2d().getTranslation();
    rejectingError = rejecting.getEstimatedPose().getTranslation().getDistance(truth);
    plainError = plain.getEstimatedPose().getTranslation().getDistance(truth);
    System.out.printf(
        "Fused translation error against the true pose: %.4f m with slip detection, %.4f m"
            + " without%n",
        rejectingError, plainError);
  }

  private static void run(double volts, double seconds) {
    Arrays.fill(driveVolts, volts);
    int loops = (int) Math.round(seconds / LOOP);
    for (int loop = 0; loop < loops; loop++) {
      rejecting.odometryUpdate(gyroHeading(), modulePositions());
      plain.odometryUpdate(gyroHeading(), modulePositions());
      rejecting.log();
      plain.log();
      flagged.add(backend.getLastValue("/Rejecting/Odometry/ModuleSlipDetected", boolean[].class));

      // What Drive logs as Sim/ModuleSlip: ORed over the sub-steps.
      var slip = new boolean[MODULES];
      var steerVolts = new double[MODULES];
      for (int step = 0; step < SUB_STEPS; step++) {
        double rail = sim.batteryVoltage().in(Volts);
        for (int i = 0; i < MODULES; i++) {
          steerVolts[i] =
              steerLoops[i].calculate(
                  DriveConstants.steerMotorRotations(state[i].azimuthRotations()), SUB_STEP, rail);
        }
        state = sim.update(driveVolts, steerVolts, SUB_STEP);
        for (int i = 0; i < MODULES; i++) {
          slip[i] |= state[i].slipping();
        }
      }
      slipped.add(slip);
      now += LOOP;
      maxYawRate = Math.max(maxYawRate, Math.abs(sim.trueVelocity().omega));
    }
  }

  @AfterAll
  static void close() {
    TelemetryRegistry.reset();
    backend.close();
  }

  @Test
  void leavingSlippingWheelsOutKeepsTheEstimateCloserToTheTruePose() {
    assertTrue(slipped.stream().anyMatch(SlipDetectionSimTest::any), "no wheel slipped");
    assertTrue(maxYawRate > 0.3, "the hub was hit square, turning at most " + maxYawRate);
    assertTrue(
        rejectingError < plainError,
        "with detection " + rejectingError + " m off, without " + plainError + " m");
  }

  @Test
  void everyFlaggedCycleIsOneThePlantSlippedNear() {
    int flaggedCycles = 0;
    for (int cycle = 0; cycle < flagged.size(); cycle++) {
      for (int i = 0; i < MODULES; i++) {
        if (!flagged.get(cycle)[i]) {
          continue;
        }
        flaggedCycles++;
        assertTrue(slippedNear(cycle, i), "module " + i + " flagged at cycle " + cycle);
      }
    }
    assertTrue(flaggedCycles > 0, "nothing was flagged");
  }

  @Test
  void theSlipFieldsReachTheLogFile() throws IOException {
    var names = new HashMap<Integer, String>();
    Set<String> written = new HashSet<>();
    for (var record : new DataLogReader(logFile.toString())) {
      if (record.isStart()) {
        names.put(record.getStartData().entry, record.getStartData().name);
      } else if (!record.isControl()) {
        written.add(names.get(record.getEntry()));
      }
    }
    for (var field : List.of("ModuleResidual", "ModuleSlipDetected", "ModulesUsed")) {
      var path = "/Rejecting/Odometry/" + field;
      assertTrue(written.contains(path), path + " is not in the log: " + written);
    }
  }

  private static boolean slippedNear(int cycle, int module) {
    for (int at = cycle - ALIGNMENT_CYCLES; at <= cycle + ALIGNMENT_CYCLES; at++) {
      if (at >= 0 && at < slipped.size() && slipped.get(at)[module]) {
        return true;
      }
    }
    return false;
  }

  private static boolean any(boolean[] values) {
    for (boolean value : values) {
      if (value) {
        return true;
      }
    }
    return false;
  }

  // What the Pigeon reports on a flat floor: the model's own heading, widened.
  private static Rotation3d gyroHeading() {
    return new Rotation3d(sim.truePose().toPose2d().getRotation());
  }

  private static SwerveModulePosition[] modulePositions() {
    var positions = new SwerveModulePosition[MODULES];
    for (int i = 0; i < MODULES; i++) {
      positions[i] =
          new SwerveModulePosition(
              state[i].wheelPositionRad() * DriveConstants.WHEEL_RADIUS.in(Meters),
              state[i].azimuth());
    }
    return positions;
  }
}
