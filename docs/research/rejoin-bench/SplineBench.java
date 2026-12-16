import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.math.trajectory.constraint.CentripetalAccelerationConstraint;
import org.wpilib.math.trajectory.constraint.SwerveDriveKinematicsConstraint;

// WPILib's spline generator for the same rejoin cases, timed after JIT warm-up.
public final class SplineBench {
  public static void main(String[] args) {
    double h = 0.269875;
    var kin = new SwerveDriveKinematics(new Translation2d(h, h), new Translation2d(h, -h),
        new Translation2d(-h, h), new Translation2d(-h, -h));
    Pose2d[] starts = {
      new Pose2d(1.0, -0.8, Rotation2d.fromDegrees(-90)), // tangent along the knock velocity
      new Pose2d(1.0, -1.0, Rotation2d.fromDegrees(45)),
      new Pose2d(0.5, -1.5, Rotation2d.fromDegrees(45)),
    };
    double[] startV = {1.0, 0.0, 0.707};
    String[] names = {"knocked-moving 1.28m", "at-rest 1.41m", "far 2.12m"};
    Pose2d end = new Pose2d(2.0, 0.0, Rotation2d.ZERO);
    int reps = 2000;
    for (int s = 0; s < starts.length; s++) {
      DrivetrainSplineTrajectory t = null;
      double[] times = new double[reps];
      for (int i = 0; i < reps; i++) {
        var config = new TrajectoryConfig(6.0, 4.0)
            .addConstraint(new SwerveDriveKinematicsConstraint(kin, 6.84))
            .addConstraint(new CentripetalAccelerationConstraint(4.0))
            .setStartVelocity(startV[s]).setEndVelocity(2.0);
        long t0 = System.nanoTime();
        t = DrivetrainSplineTrajectoryGenerator.generate(starts[s], List.of(), end, config);
        times[i] = (System.nanoTime() - t0) / 1e3;
      }
      java.util.Arrays.sort(times);
      System.out.printf("%-22s spline: median %.1f us p99 %.1f us max %.1f us | T=%.3f s samples=%d%n",
          names[s], times[reps / 2], times[reps * 99 / 100], times[reps - 1], t.duration(),
          t.getSamples().size());
    }
  }
}
