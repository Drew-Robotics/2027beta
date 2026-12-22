// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.Drive;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

final class ComparisonScripts {
  private ComparisonScripts() {}

  // Round midfield at 2 m/s, turning a quarter turn a second, so tags come and go in both cameras.
  record Cruise(double seconds) implements EstimatorComparison.Script {
    private static final double RADIUS = 1.8;
    private static final double SPEED = 2.0;
    private static final double SPIN = Math.toRadians(90);

    @Override
    public Pose2d target(double t) {
      double angle = SPEED / RADIUS * t;
      return new Pose2d(
          RADIUS * Math.cos(angle), RADIUS * Math.sin(angle), new Rotation2d(SPIN * t));
    }
  }

  record Hit(String name, double start, double end) {}

  // The same lap with something going wrong every five seconds.
  record Contact() implements EstimatorComparison.Script {
    private static final double PERIOD = 5.0;
    private static final Cruise LAP = new Cruise(0);
    private static final double SHOVE_NEWTONS = 1350;
    private static final double SHOVE_SECONDS = 0.2;
    private static final double REVERSAL_SPEED = 4.0;
    private static final double REVERSAL_SECONDS = 0.3;

    static final List<Hit> HITS =
        List.of(
            new Hit("shove, square", PERIOD, PERIOD + SHOVE_SECONDS),
            new Hit("shove, off centre", 2 * PERIOD, 2 * PERIOD + SHOVE_SECONDS),
            new Hit("reversals", 3 * PERIOD, 3 * PERIOD + 4 * REVERSAL_SECONDS));

    @Override
    public double seconds() {
      return 4 * PERIOD;
    }

    @Override
    public Pose2d target(double t) {
      return LAP.target(t);
    }

    @Override
    public Optional<ChassisVelocities> override(double t) {
      double into = t - HITS.get(2).start();
      if (into < 0 || t >= HITS.get(2).end()) {
        return Optional.empty();
      }
      int leg = (int) (into / REVERSAL_SECONDS);
      return Optional.of(
          new ChassisVelocities(leg % 2 == 0 ? REVERSAL_SPEED : -REVERSAL_SPEED, 0, 0));
    }

    @Override
    public void disturb(double t, Drive drive) {
      for (int i = 0; i < 2; i++) {
        if (Math.abs(t - HITS.get(i).start()) < EstimatorComparison.LOOP / 2) {
          var at = i == 0 ? Translation2d.ZERO : new Translation2d(0.35, 0.35);
          drive.shoveInSim(0, SHOVE_NEWTONS, at, Seconds.of(SHOVE_SECONDS));
        }
      }
    }
  }

  // The 2026 case: hub tags at range from one camera, on an arc round the red hub, aiming at it
  // with the heading swinging past it.
  record HubAim(double seconds) implements EstimatorComparison.Script {
    static final Translation2d HUB = new Translation2d(-3.65, 0);
    private static final double SWING = Math.toRadians(15);

    @Override
    public Pose2d target(double t) {
      double range = 4.2 + 1.3 * Math.sin(0.35 * t);
      double bearing = Math.toRadians(30) * Math.sin(0.5 * t);
      var position = HUB.plus(new Translation2d(range, new Rotation2d(bearing)));
      return new Pose2d(
          position, new Rotation2d(bearing + Math.PI + SWING * Math.sin(2 * Math.PI * 0.8 * t)));
    }
  }
}
