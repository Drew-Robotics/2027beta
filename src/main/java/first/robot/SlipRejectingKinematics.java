// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.Kinematics;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

// SwerveDriveKinematics, except that each odometry twist leaves out the wheels that disagree with
// one rigid chassis. Odometry3d calls toTwist2d once per update, so each call is one cycle, and
// the gyro's yaw and the cycle's length have to be handed in first: the interface carries only
// wheels.
public final class SlipRejectingKinematics
    implements Kinematics<
        SwerveModulePosition[], SwerveModuleVelocity[], SwerveModuleAcceleration[]> {
  private static final int MODULES = 4;
  private static final int MIN_MODULES = 2;
  private static final double LIMIT = DriveConstants.SLIP_RESIDUAL_LIMIT.in(MetersPerSecond);

  private final SwerveDriveKinematics kinematics;
  private final boolean rejecting;
  private final double[] moduleX = new double[MODULES];
  private final double[] moduleY = new double[MODULES];

  private final double[] dx = new double[MODULES];
  private final double[] dy = new double[MODULES];
  private final double[] alongX = new double[MODULES];
  private final double[] alongY = new double[MODULES];
  private final double[] moduleResiduals = new double[MODULES];
  private final boolean[] flagged = new boolean[MODULES];
  private final int[] outlierCycles = new int[MODULES];
  private final int[] holdCycles = new int[MODULES];
  private int usedModules = MODULES;
  private double yawDelta;
  private double cycleSeconds = Constants.LOOP_PERIOD.in(Seconds);
  private double lastDx;
  private double lastDy;

  public SlipRejectingKinematics(SwerveDriveKinematics kinematics, boolean rejecting) {
    this.kinematics = kinematics;
    this.rejecting = rejecting;
    Translation2d[] modules = kinematics.getModules();
    for (int i = 0; i < MODULES; i++) {
      moduleX[i] = modules[i].getX();
      moduleY[i] = modules[i].getY();
    }
  }

  public void startCycle(double gyroYawDeltaRadians, double seconds) {
    yawDelta = gyroYawDeltaRadians;
    cycleSeconds = seconds;
  }

  @Override
  public Twist2d toTwist2d(SwerveModulePosition[] start, SwerveModulePosition[] end) {
    // Each wheel's travel with the gyro's rotation taken out, so a rigid chassis leaves all four
    // equal to its translation, and only (dx, dy) is fitted.
    for (int i = 0; i < MODULES; i++) {
      double distance = end[i].distance - start[i].distance;
      alongX[i] = end[i].angle.getCos();
      alongY[i] = end[i].angle.getSin();
      dx[i] = distance * alongX[i] + yawDelta * moduleY[i];
      dy[i] = distance * alongY[i] - yawDelta * moduleX[i];
    }
    int all = (1 << MODULES) - 1;
    for (int i = 0; i < MODULES; i++) {
      moduleResiduals[i] = leaveOneOut(i, all) / cycleSeconds;
    }
    int agreeing = consensus();
    int reference = agreeing == 0 ? all : agreeing;
    lastDx = mean(dx, reference);
    lastDy = mean(dy, reference);
    updateFlags(agreeing);

    int used = 0;
    for (int i = 0; i < MODULES; i++) {
      if (!flagged[i]) {
        used |= 1 << i;
      }
    }
    if (Integer.bitCount(used) < MIN_MODULES) {
      used = all;
    }
    if (!rejecting) {
      usedModules = MODULES;
      return kinematics.toTwist2d(start, end);
    }
    usedModules = Integer.bitCount(used);
    return new Twist2d(mean(dx, used), mean(dy, used), yawDelta);
  }

  // The largest set of wheels that agree with each other, or none. Two pairs can agree equally,
  // both wheels on one axle spinning up together, and then the pair that kept the chassis's last
  // motion is believed: the body's speed cannot change by a slip's worth in one cycle. Four
  // wheels scattered every way have no consensus, and every wheel is an outlier.
  private int consensus() {
    int best = 0;
    double bestJump = Double.POSITIVE_INFINITY;
    for (int size = MODULES; size >= MIN_MODULES && best == 0; size--) {
      for (int set = 1; set < 1 << MODULES; set++) {
        if (Integer.bitCount(set) != size || !agrees(set)) {
          continue;
        }
        double jump = Math.hypot(mean(dx, set) - lastDx, mean(dy, set) - lastDy);
        if (jump < bestJump) {
          best = set;
          bestJump = jump;
        }
      }
    }
    return best;
  }

  private boolean agrees(int set) {
    for (int i = 0; i < MODULES; i++) {
      if ((set & 1 << i) != 0 && leaveOneOut(i, set) > LIMIT * cycleSeconds) {
        return false;
      }
    }
    return true;
  }

  private void updateFlags(int agreeing) {
    for (int i = 0; i < MODULES; i++) {
      boolean outlier = (agreeing & 1 << i) == 0;
      outlierCycles[i] = outlier ? outlierCycles[i] + 1 : 0;
      if (outlierCycles[i] >= DriveConstants.SLIP_ONSET_CYCLES) {
        holdCycles[i] = DriveConstants.SLIP_HOLD_CYCLES;
        flagged[i] = true;
      } else if (holdCycles[i] > 0) {
        holdCycles[i]--;
        flagged[i] = true;
      } else {
        flagged[i] = false;
      }
    }
  }

  // Along the wheel only, which is all its encoder measures. Across it, a wheel reports nothing,
  // and a difference there is the fit's own rotation, not anything the wheel said.
  private double leaveOneOut(int module, int set) {
    int others = set & ~(1 << module);
    return Math.abs(
        (dx[module] - mean(dx, others)) * alongX[module]
            + (dy[module] - mean(dy, others)) * alongY[module]);
  }

  private static double mean(double[] values, int set) {
    double sum = 0;
    for (int i = 0; i < MODULES; i++) {
      if ((set & 1 << i) != 0) {
        sum += values[i];
      }
    }
    return sum / Integer.bitCount(set);
  }

  // Metres per second, each wheel's distance from the fit of the other three, along the wheel.
  public double[] residuals() {
    return moduleResiduals.clone();
  }

  public boolean[] slipDetected() {
    return flagged.clone();
  }

  public int modulesUsed() {
    return usedModules;
  }

  @Override
  public ChassisVelocities toChassisVelocities(SwerveModuleVelocity[] wheelVelocities) {
    return kinematics.toChassisVelocities(wheelVelocities);
  }

  @Override
  public SwerveModuleVelocity[] toWheelVelocities(ChassisVelocities chassisVelocities) {
    return kinematics.toWheelVelocities(chassisVelocities);
  }

  @Override
  public ChassisAccelerations toChassisAccelerations(SwerveModuleAcceleration[] accelerations) {
    return kinematics.toChassisAccelerations(accelerations);
  }

  @Override
  public SwerveModuleAcceleration[] toWheelAccelerations(ChassisAccelerations accelerations) {
    return kinematics.toWheelAccelerations(accelerations);
  }

  @Override
  public SwerveModulePosition[] copy(SwerveModulePosition[] positions) {
    return kinematics.copy(positions);
  }

  @Override
  public void copyInto(SwerveModulePosition[] from, SwerveModulePosition[] into) {
    kinematics.copyInto(from, into);
  }

  @Override
  public SwerveModulePosition[] interpolate(
      SwerveModulePosition[] start, SwerveModulePosition[] end, double t) {
    return kinematics.interpolate(start, end, t);
  }
}
