// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import org.wpilib.math.estimator.PoseEstimator3d;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator3d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.Odometry3d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryTable;

public final class PoseEstimator {
  // Never read: visionUpdate sets the vision deviations on every call, before the estimator uses
  // them. An infinite sigma is a gain of exactly zero, which is what a measurement that somehow
  // arrived without one deserves.
  private static final Matrix<N4, N1> UNSET_VISION_STD_DEVS =
      VecBuilder.fill(
          Double.POSITIVE_INFINITY,
          Double.POSITIVE_INFINITY,
          Double.POSITIVE_INFINITY,
          Double.POSITIVE_INFINITY);

  private static final double BUFFER_SECONDS = DriveConstants.ESTIMATOR_BUFFER.in(Seconds);
  private static final double LOOP_SECONDS = Constants.LOOP_PERIOD.in(Seconds);

  private record Accepted(double timestamp, Pose3d pose, Matrix<N4, N1> stdDevs) {}

  private final SlipRejectingKinematics slipRejecting;
  private final PoseEstimator3d<SwerveModulePosition[]> fused;
  private final SwerveDrivePoseEstimator3d odometryOnly;
  private final TelemetryTable odometryLog;
  private final TelemetryTable visionLog;

  private final Rotation2d gyroYawAtBoot;
  private Rotation2d gyroYaw;

  // Teleop's heading is the gyro plus this, never the estimate, so a vision update cannot move a
  // driver's forward. Null until a seed or a rezero says where the robot points.
  private Rotation2d driverHeadingOffset;

  private final DoubleSupplier clock;

  private double lastReset = Double.NEGATIVE_INFINITY;

  // PoseEstimator3d deletes every vision update newer than one it is handed, so these are kept, in
  // capture order, to hand back after a measurement that arrives late.
  private final List<Accepted> accepted = new ArrayList<>();
  private double newestOdometry = Double.NaN;
  private double lastOdometry = Double.POSITIVE_INFINITY;
  private long replays;

  public PoseEstimator(
      SwerveDriveKinematics kinematics,
      Rotation3d gyroHeading,
      SwerveModulePosition[] modulePositions,
      Pose2d bootPose,
      TelemetryTable log) {
    this(kinematics, gyroHeading, modulePositions, bootPose, log, true);
  }

  public PoseEstimator(
      SwerveDriveKinematics kinematics,
      Rotation3d gyroHeading,
      SwerveModulePosition[] modulePositions,
      Pose2d bootPose,
      TelemetryTable log,
      boolean rejectSlip) {
    this(
        kinematics,
        gyroHeading,
        modulePositions,
        bootPose,
        log,
        Timer::getMonotonicTimestamp,
        rejectSlip);
  }

  // Only the fused estimate leaves slipping wheels out. Odometry-only stays WPILib's, the plain
  // wheel record that the fused estimate's gap from it is measured against.
  PoseEstimator(
      SwerveDriveKinematics kinematics,
      Rotation3d gyroHeading,
      SwerveModulePosition[] modulePositions,
      Pose2d bootPose,
      TelemetryTable log,
      DoubleSupplier monotonicClock,
      boolean rejectSlip) {
    clock = monotonicClock;
    odometryLog = log.getTable("Odometry");
    visionLog = log.getTable("Vision");
    slipRejecting = new SlipRejectingKinematics(kinematics, rejectSlip);
    fused =
        new PoseEstimator3d<>(
            new Odometry3d<>(slipRejecting, gyroHeading, modulePositions, new Pose3d(bootPose)),
            DriveConstants.STATE_STD_DEVS,
            UNSET_VISION_STD_DEVS);
    odometryOnly = estimator(kinematics, gyroHeading, modulePositions, bootPose);
    gyroYawAtBoot = gyroHeading.toRotation2d();
    gyroYaw = gyroYawAtBoot;
  }

  private static SwerveDrivePoseEstimator3d estimator(
      SwerveDriveKinematics kinematics,
      Rotation3d gyroHeading,
      SwerveModulePosition[] modulePositions,
      Pose2d bootPose) {
    return new SwerveDrivePoseEstimator3d(
        kinematics,
        gyroHeading,
        modulePositions,
        new Pose3d(bootPose),
        DriveConstants.STATE_STD_DEVS,
        UNSET_VISION_STD_DEVS);
  }

  public void odometryUpdate(Rotation3d gyroHeading, SwerveModulePosition... modulePositions) {
    // Stamped here rather than left to update(), which keys its buffer on a clock whose time base
    // something else is allowed to replace. Vision hands us instants on this one, and a buffer
    // keyed on a different clock drops every measurement without a word. One read, so the two
    // estimators are also keyed identically.
    double now = clock.getAsDouble();
    var yaw = gyroHeading.toRotation2d();
    // Never shorter than one loop: an overrun is a longer cycle, but a short one is only jitter,
    // or a test feeding odometry faster than the real clock it reads.
    double cycle = Math.max(now - lastOdometry, LOOP_SECONDS);
    slipRejecting.startCycle(yaw.minus(gyroYaw).getRadians(), cycle);
    lastOdometry = now;
    gyroYaw = yaw;
    fused.updateWithTime(now, gyroHeading, modulePositions);
    odometryOnly.updateWithTime(now, gyroHeading, modulePositions);
    newestOdometry = now;
    accepted.removeIf(m -> !inBuffer(m.timestamp()));
  }

  public void visionUpdate(Pose3d measurement, double timestamp, Matrix<N4, N1> stdDevs) {
    // Logged before the measurement lands, so the residual is the disagreement the estimator was
    // handed rather than what the Kalman gain left of it.
    visionLog.log("Measurement", measurement, Pose3d.struct);
    fused
        .sampleAt(timestamp)
        .ifPresent(at -> visionLog.log("Residual", measurement.minus(at), Transform3d.struct));
    visionLog.log("Age", Seconds.of(clock.getAsDouble() - timestamp));
    visionLog.log("StdDevs", stdDevs.getData());

    fused.addVisionMeasurement(measurement, timestamp, stdDevs);
    if (inBuffer(timestamp)) {
      replayAfter(new Accepted(timestamp, measurement, stdDevs));
    }
    visionLog.log("Replays", replays);
  }

  private void replayAfter(Accepted measurement) {
    int at = accepted.size();
    while (at > 0 && accepted.get(at - 1).timestamp() > measurement.timestamp()) {
      at--;
    }
    var deleted = List.copyOf(accepted.subList(at, accepted.size()));
    accepted.add(at, measurement);
    if (deleted.isEmpty()) {
      return;
    }
    replays++;
    for (var later : deleted) {
      fused.addVisionMeasurement(later.pose(), later.timestamp(), later.stdDevs());
    }
  }

  // Empty since a reset, which clears PoseEstimator3d's odometry buffer too.
  private boolean inBuffer(double timestamp) {
    return !Double.isNaN(newestOdometry) && timestamp >= newestOdometry - BUFFER_SECONDS;
  }

  public void resetPose(Pose2d pose) {
    // Both, always. Reset one and the gap between them stops being wheel error and becomes wheel
    // error plus this offset, with nothing in the log to say which.
    // Drive's yaw-rate history is deliberately not among them: yaw rate is frame-independent, and
    // clearing it here would reject every vision frame for the whole history from autonomousInit.
    var widened = new Pose3d(pose);
    fused.resetPose(widened);
    odometryOnly.resetPose(widened);
    accepted.clear();
    newestOdometry = Double.NaN;
    lastReset = clock.getAsDouble();
    // A seed says where the robot points, which is what teleop needs after an auto that started
    // with its front to the driver.
    driverHeadingOffset = pose.getRotation().minus(gyroYaw);
  }

  // Until something sets it, the robot is assumed to have been switched on facing away from its
  // driver, on whichever alliance the Driver Station says now: it can arrive, or be changed, after
  // boot.
  public Rotation2d driverHeading(boolean onRed) {
    var offset =
        driverHeadingOffset != null
            ? driverHeadingOffset
            : FieldConstants.facingAwayFromDriver(onRed).minus(gyroYawAtBoot);
    return gyroYaw.plus(offset);
  }

  // The driver's word that the robot is facing away from them now.
  public void rezeroDriverHeading(boolean onRed) {
    driverHeadingOffset = FieldConstants.facingAwayFromDriver(onRed).minus(gyroYaw);
  }

  // On the monotonic clock vision stamps its captures with. A capture before it saw the robot
  // somewhere the reset just said it is not.
  public double lastResetTimestamp() {
    return lastReset;
  }

  public Pose2d getEstimatedPose() {
    return fused.getEstimatedPosition().toPose2d();
  }

  public Pose3d getEstimatedPose3d() {
    return fused.getEstimatedPosition();
  }

  Optional<Pose3d> sampleAt(double timestamp) {
    return fused.sampleAt(timestamp);
  }

  // Empty from a reset until the next odometry update.
  public Optional<Rotation2d> headingAt(double timestamp) {
    return fused.sampleAt(timestamp).map(pose -> pose.getRotation().toRotation2d());
  }

  public boolean slipping() {
    for (boolean slip : slipRejecting.slipDetected()) {
      if (slip) {
        return true;
      }
    }
    return false;
  }

  public Pose3d getOdometryOnlyPose() {
    return odometryOnly.getEstimatedPosition();
  }

  double[] replayWindow() {
    return accepted.stream().mapToDouble(Accepted::timestamp).toArray();
  }

  public void log() {
    odometryLog.log("EstimatedPose", getEstimatedPose3d(), Pose3d.struct);
    odometryLog.log("OdometryOnlyPose", getOdometryOnlyPose(), Pose3d.struct);
    odometryLog.log("ModuleResidual", slipRejecting.residuals());
    odometryLog.log("ModuleSlipDetected", slipRejecting.slipDetected());
    odometryLog.log("ModulesUsed", slipRejecting.modulesUsed());
  }
}
