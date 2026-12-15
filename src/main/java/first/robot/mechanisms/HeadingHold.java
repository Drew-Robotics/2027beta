// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.DriveConstants;
import org.wpilib.math.util.MathUtil;

// Keeps the gyro's yaw while the driver translates with the right stick released. Every angle is
// raw gyro yaw in radians, never the driver heading or the estimate, so neither a rezero nor a
// vision update can turn the robot.
final class HeadingHold {
  private static final double KP = DriveConstants.HEADING_HOLD_KP;
  private static final double KD = DriveConstants.HEADING_HOLD_KD;
  private static final double MAX = DriveConstants.HEADING_HOLD_MAX_OMEGA.in(RadiansPerSecond);
  private static final double CLIP_WIDTH = DriveConstants.HEADING_HOLD_CLIP.in(Radians);
  private static final double CAPTURE_RATE =
      DriveConstants.HEADING_HOLD_CAPTURE_RATE.in(RadiansPerSecond);
  private static final double CAPTURE_TIMEOUT =
      DriveConstants.HEADING_HOLD_CAPTURE_TIMEOUT.in(Seconds);

  private boolean active;
  private double targetYaw;
  private double releasedAt = Double.NaN;

  // The omega to add to the driver's, in rad/s.
  double update(
      double yaw, double yawRate, boolean translating, boolean turning, double nowSeconds) {
    if (turning || !translating) {
      active = false;
      releasedAt = Double.NaN;
      return 0;
    }
    if (!active) {
      if (Double.isNaN(releasedAt)) {
        releasedAt = nowSeconds;
      }
      if (Math.abs(yawRate) >= CAPTURE_RATE && nowSeconds - releasedAt < CAPTURE_TIMEOUT) {
        return 0;
      }
      active = true;
      targetYaw = yaw;
    }
    targetYaw = clip(targetYaw, yaw);
    return correction(targetYaw, yaw, yawRate);
  }

  boolean isActive() {
    return active;
  }

  double target() {
    return targetYaw;
  }

  // D on the measurement rather than the error, so the capture itself does not kick.
  static double correction(double target, double yaw, double yawRate) {
    return Math.clamp(KP * MathUtil.angleModulus(target - yaw) - KD * yawRate, -MAX, MAX);
  }

  static double clip(double target, double yaw) {
    double error = MathUtil.angleModulus(target - yaw);
    return error > CLIP_WIDTH || error < -CLIP_WIDTH
        ? MathUtil.angleModulus(yaw + Math.clamp(error, -CLIP_WIDTH, CLIP_WIDTH))
        : target;
  }
}
