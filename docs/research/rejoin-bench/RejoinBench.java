import static org.wpilib.math.optimization.Constraints.bounds;
import static org.wpilib.math.optimization.Constraints.eq;
import static org.wpilib.math.optimization.Constraints.le;

import org.wpilib.math.autodiff.Variable;
import org.wpilib.math.autodiff.VariableMatrix;
import org.wpilib.math.autodiff.VariablePool;
import org.wpilib.math.optimization.Problem;
import org.wpilib.math.optimization.solver.ExitStatus;
import org.wpilib.math.optimization.solver.Options;

// Time-optimal swerve rejoin: from a measured state to a path sample's full state, with
// TrajoptLib's swerve model (per-module force, wheel speed and force limits, F=ma, tau=J alpha).
public final class RejoinBench {
  static final double MASS = 56.69904625, MOI = 5.5, R = 0.0508, GEAR = 5.2734375;
  static final double V_WHEEL = 710.4188187317719 / GEAR * R;
  static final double F_WHEEL =
      Math.min(1.0236966824644549 * GEAR / R, 1.5 * MASS * 9.8 / 4);
  static final double[][] MOD = {
    {0.269875, 0.269875}, {0.269875, -0.269875}, {-0.269875, 0.269875}, {-0.269875, -0.269875}
  };

  // state: x y theta vx vy omega
  record Result(ExitStatus status, double setupMs, double solveMs, int iters, double duration,
      double[][] guess) {}

  static Result solve(double[] s0, double[] s1, int N, double[][] warm, boolean countIters) {
    long t0 = System.nanoTime();
    try (var pool = new VariablePool(); var p = new Problem()) {
      VariableMatrix X = p.decisionVariable(6, N + 1);
      VariableMatrix A = p.decisionVariable(3, N + 1);
      VariableMatrix[] Fx = new VariableMatrix[4], Fy = new VariableMatrix[4];
      for (int m = 0; m < 4; m++) {
        Fx[m] = p.decisionVariable(1, N + 1);
        Fy[m] = p.decisionVariable(1, N + 1);
      }
      Variable dt = p.decisionVariable();

      double dist = Math.hypot(s1[0] - s0[0], s1[1] - s0[1]);
      double tGuess = Math.max(0.3, 2 * Math.sqrt(dist / (4 * F_WHEEL / MASS)) * 1.5);
      if (warm != null) {
        for (int i = 0; i < 6; i++) for (int k = 0; k <= N; k++) X.get(i, k).setValue(warm[i][k]);
        for (int i = 0; i < 3; i++) for (int k = 0; k <= N; k++) A.get(i, k).setValue(warm[6 + i][k]);
        for (int m = 0; m < 4; m++) for (int k = 0; k <= N; k++) {
          Fx[m].get(0, k).setValue(warm[9 + m][k]);
          Fy[m].get(0, k).setValue(warm[13 + m][k]);
        }
        dt.setValue(warm[17][0]);
      } else {
        dt.setValue(tGuess / N);
        for (int k = 0; k <= N; k++) {
          double f = (double) k / N;
          for (int i = 0; i < 3; i++) X.get(i, k).setValue(s0[i] + f * (s1[i] - s0[i]));
          for (int i = 3; i < 6; i++) X.get(i, k).setValue(s0[i] + f * (s1[i] - s0[i]));
        }
      }

      p.subjectTo(bounds(0.0, dt, 0.1));
      Variable half = dt.times(dt).times(0.5);
      for (int k = 0; k < N; k++) {
        for (int i = 0; i < 3; i++) {
          p.subjectTo(eq(X.get(i, k + 1),
              X.get(i, k).plus(X.get(i + 3, k).times(dt)).plus(A.get(i, k).times(half))));
          p.subjectTo(eq(X.get(i + 3, k + 1), X.get(i + 3, k).plus(A.get(i, k).times(dt))));
        }
      }
      for (int k = 0; k <= N; k++) {
        Variable c = Variable.cos(X.get(2, k)), s = Variable.sin(X.get(2, k));
        Variable vx = X.get(3, k), vy = X.get(4, k), w = X.get(5, k);
        // robot-relative chassis velocity
        Variable vrx = vx.times(c).plus(vy.times(s));
        Variable vry = vy.times(c).minus(vx.times(s));
        Variable sumFx = new Variable(0.0), sumFy = new Variable(0.0), tau = new Variable(0.0);
        for (int m = 0; m < 4; m++) {
          Variable wx = vrx.minus(w.times(MOD[m][1]));
          Variable wy = vry.plus(w.times(MOD[m][0]));
          p.subjectTo(le(wx.times(wx).plus(wy.times(wy)), V_WHEEL * V_WHEEL));
          Variable fx = Fx[m].get(0, k), fy = Fy[m].get(0, k);
          p.subjectTo(le(fx.times(fx).plus(fy.times(fy)), F_WHEEL * F_WHEEL));
          sumFx = sumFx.plus(fx);
          sumFy = sumFy.plus(fy);
          // module position rotated into the field frame, crossed with field-frame force
          Variable rx = c.times(MOD[m][0]).minus(s.times(MOD[m][1]));
          Variable ry = s.times(MOD[m][0]).plus(c.times(MOD[m][1]));
          tau = tau.plus(rx.times(fy).minus(ry.times(fx)));
        }
        p.subjectTo(eq(sumFx, A.get(0, k).times(MASS)));
        p.subjectTo(eq(sumFy, A.get(1, k).times(MASS)));
        p.subjectTo(eq(tau, A.get(2, k).times(MOI)));
      }
      for (int i = 0; i < 6; i++) {
        p.subjectTo(eq(X.get(i, 0), s0[i]));
        p.subjectTo(eq(X.get(i, N), s1[i]));
      }
      p.minimize(dt.times(N));

      int[] iters = {0};
      if (countIters) {
        p.addCallback(info -> { iters[0] = info.iteration; return false; });
      }
      long t1 = System.nanoTime();
      ExitStatus st = p.solve(new Options().withTolerance(1e-4).withTimeout(5.0));
      long t2 = System.nanoTime();

      double[][] out = new double[18][N + 1];
      for (int i = 0; i < 6; i++) for (int k = 0; k <= N; k++) out[i][k] = X.value(i, k);
      for (int i = 0; i < 3; i++) for (int k = 0; k <= N; k++) out[6 + i][k] = A.value(i, k);
      for (int m = 0; m < 4; m++) for (int k = 0; k <= N; k++) {
        out[9 + m][k] = Fx[m].value(0, k);
        out[13 + m][k] = Fy[m].value(0, k);
      }
      out[17][0] = dt.value();
      return new Result(st, (t1 - t0) / 1e6, (t2 - t1) / 1e6, iters[0], dt.value() * N, out);
    }
  }

  static double median(double[] a) {
    double[] b = a.clone();
    java.util.Arrays.sort(b);
    return b[b.length / 2];
  }

  public static void main(String[] args) {
    int reps = args.length > 0 ? Integer.parseInt(args[0]) : 15;
    // target: a path sample 1 m ahead of the robot's lateral offset, moving along +x at 2 m/s
    double[] target = {2.0, 0.0, 0.0, 2.0, 0.0, 0.0};
    double[][] starts = {
      {1.0, -0.8, 0.3, 0.0, -1.0, 0.5}, // knocked: 1.28 m away, still moving away, spinning
      {1.0, -1.0, 0.0, 0.0, 0.0, 0.0},  // at rest 1.41 m away
      {0.5, -1.5, -0.6, 0.5, -0.5, 0.0}, // 2.1 m away
    };
    String[] names = {"knocked-moving 1.28m", "at-rest 1.41m", "far 2.12m"};
    System.out.printf("os=%s arch=%s java=%s cpus=%d%n", System.getProperty("os.name"),
        System.getProperty("os.arch"), System.getProperty("java.version"),
        Runtime.getRuntime().availableProcessors());
    System.out.printf("V_WHEEL=%.3f m/s F_WHEEL=%.1f N%n", V_WHEEL, F_WHEEL);
    // JIT and native warm-up
    for (int i = 0; i < 5; i++) solve(starts[0], target, 20, null, false);
    for (int s = 0; s < starts.length; s++) {
      for (int N : (args.length > 1 ? java.util.Arrays.stream(args[1].split(",")).mapToInt(Integer::parseInt).toArray() : new int[] {15, 25, 40})) {
        double[] setup = new double[reps], solveT = new double[reps], warmT = new double[reps],
            warmSetup = new double[reps];
        Result r = null, w = null;
        for (int i = 0; i < reps; i++) {
          r = solve(starts[s], target, N, null, false);
          setup[i] = r.setupMs();
          solveT[i] = r.solveMs();
          // the same problem 20 ms later: robot moved ~2 cm along its first planned step,
          // re-solved from the previous answer
          double[] s2 = starts[s].clone();
          s2[0] += 0.02; s2[1] += 0.01;
          w = solve(s2, target, N, r.guess(), false);
          warmSetup[i] = w.setupMs();
          warmT[i] = w.solveMs();
        }
        Result ri = solve(starts[s], target, N, null, true);
        Result wi = solve(new double[] {starts[s][0] + 0.02, starts[s][1] + 0.01, starts[s][2],
            starts[s][3], starts[s][4], starts[s][5]}, target, N, ri.guess(), true);
        double maxF = 0;
        for (int m = 0; m < 4; m++) for (int k = 0; k <= N; k++)
          maxF = Math.max(maxF, Math.hypot(r.guess()[9 + m][k], r.guess()[13 + m][k]));
        System.out.printf(
            "%-22s N=%2d cold: %s iters=%3d setup=%6.2f ms solve=%7.2f ms (max %7.2f) | warm: %s"
                + " iters=%3d setup=%6.2f solve=%7.2f ms (max %7.2f) | T=%.3f s maxF=%.1f N%n",
            names[s], N, r.status(), ri.iters(), median(setup), median(solveT),
            java.util.Arrays.stream(solveT).max().getAsDouble(), w.status(), wi.iters(),
            median(warmSetup), median(warmT), java.util.Arrays.stream(warmT).max().getAsDouble(),
            r.duration(), maxF);
      }
    }
  }
}
