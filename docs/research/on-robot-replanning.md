# Replanning back onto the path after a knock

**Research for:** [Drew-Robotics/2027beta#218](https://github.com/Drew-Robotics/2027beta/issues/218)
**Date:** 2026-12-15

Builds on [`choreo.md`](choreo.md) and does not repeat it. Read §8 of that file for the fork's
motor model and §1 for ChoreoLib's status.

## Source and trust level

- **[measured]**: I ran it and read the number off the run. The harness is
  [`rejoin-bench/`](rejoin-bench/); §3 gives the machines and conditions.
- **[source]**: read from a named file at a named commit or tag.
- **[inferred]**: reasoning or arithmetic on top of the above. Treat as a hypothesis.

### Versions read

| Thing | Coordinate |
| --- | --- |
| WPILib | allwpilib `afecc1194` (`2027.0.0-alpha-8-210-gafecc1194`, what `build.gradle` pins), cloned fresh: `~/dev/allwpilib` is not on this machine |
| Sleipnir in WPILib | `v0.6.6` (`upstream_utils/sleipnir.py:49`, upgraded in allwpilib `f4adfe714`, #9386) |
| Choreo / TrajoptLib | `main` at `96db2ec` (2026-12-13); release `v2027.0.0-alpha-3` (`3a9e15f`) |
| Sleipnir | `main` at `f997a04` (2026-12-14); tag `v0.6.6` |
| PathPlanner | `v2026.1.2` (`e02bbf3`); branch `2027` at `7fbd798` (2026-10-03); `v2024.1.5` for the removed replanning |
| 2053 | `frc2053/Robot2026` `main`, `ResilientFollowPathCommand.java` last touched in `44468fa11` (2026-04-12) |
| 6328 | `Mechanical-Advantage/RobotCode2025Public` `main` |
| Bench SystemCore | `192.168.1.202`, LimelightOS `d9df0ff0`, Linux `6.12.121-v8-16k` `PREEMPT_RT` aarch64, Raspberry Pi 5, 4 cores, `ondemand` at 2.4 GHz, glibc 2.42, Temurin 25.0.2 |

---

## Summary

1. **The solver Choreo uses is already on the robot.** [source, measured] WPILib 2027 ships
   Sleipnir with a Java API (`org.wpilib.math.optimization.Problem`, `OCP`,
   `org.wpilib.math.autodiff.Variable`) in `wpimath-java`, and its `linuxsystemcore`
   `libwpimathjni.so` exports the `ProblemJNI` symbols. Robot code can pose and solve a
   TrajoptLib-shaped swerve problem with no new dependency. TrajoptLib itself has no robot-side
   artifact or JNI.
2. **A 1.3 to 2.1 m rejoin solves in 20 to 70 ms on the bench SystemCore** at 8 to 15 samples,
   and in 3 to 14 ms on an M-series Mac. [measured] That fits the issue's "about 100 ms,
   asynchronous" budget but not a 5 ms loop. A bad horizon bound fails slowly (0.3 to 1.1 s to
   report infeasible), so it needs a timeout and a fallback. The SystemCore is about 10 to 13 times
   slower per iteration than the Mac.
3. **The lighter options give up the wheel force and the drive's limits.** [source] WPILib's
   spline generator (about 0.2 to 0.4 ms median on the SystemCore [measured]) plans a scalar speed
   along a curve, with the heading tied to the tangent and no per-wheel force. A seeded trapezoid
   (the repo's `DriveToPoseController`) gives up the rejoin velocity. PathPlanner's AD\* finds a
   grid path round obstacles and then re-times it with its own motor model, but it is a Commands v2
   library.
4. **Prior art rejoins either at the frozen sample (2053, us) or ahead of the nearest point**
   (PathPlanner 2024's replanning, removed in 2025). [source] Nobody in the FRC code read here
   solves an optimal rejoin on the robot. 6328 runs TrajoptLib through a gRPC service, but at build
   time on a workstation.
5. **Recommendation:** keep the P-return for now, and give it an acceleration limit and a
   rejoin target that moves along the path. Prototype an on-robot Sleipnir rejoin behind a
   timeout only if logs show knocks costing real time (§7).

---

## 1. What runs today

[source] `HolonomicPathFollower` holds the sample once the translation error has stayed above
0.25 m for 0.1 s. While paused it returns `clampTranslation(correction)`: P on the error only,
scaled down to `MAX_VELOCITY`, with no velocity feedforward, acceleration or wheel force
(`src/main/java/first/robot/HolonomicPathFollower.java`, `nextFieldRelativeVelocities`,
`currentAcceleration`, `currentWheelForce`). The gains are `5.0` m/s per metre
(`DriveConstants.PATH_FOLLOWER`), so any error above about 1.4 m saturates at the 6.84 m/s
nameplate `MAX_VELOCITY`. ADR 0011 gives the reasons.

[source] 2053's `ResilientFollowPathCommand` does the same pause, with nearly the same thresholds
(0.254 m and 0.10 m, lines 183–184, and no 0.1 s dwell), but differs in three ways:

- It still sends the frozen state's velocity feedforward and module feedforwards while paused.
  `PPHolonomicDriveController.calculateRobotRelativeSpeeds` adds `targetState.fieldSpeeds`
  (PathPlanner `v2026.1.2`, lines 98–99, 118), and line 299 passes `targetState.feedforwards`.
- It ignores errors for the first 0.25 s (`kGracePeriodSeconds`).
- It resumes the clock after a 2 s pause whatever the error (`kPauseTimeoutSeconds`, lines
  260–262).

ADR 0011 already records why we did not copy the resume.

---

## 2. Choreo's solver on the SystemCore

### 2.1 WPILib already carries Sleipnir, with Java bindings

- [source] allwpilib vendors Sleipnir `v0.6.6` under `wpimath/src/main/native/thirdparty/sleipnir`
  (`upstream_utils/sleipnir.py:48–49`).
- [source] It exposes it to Java:
  - `wpimath/src/main/java/org/wpilib/math/optimization/{Problem,OCP,Constraints,Multistart}.java`
  - `.../optimization/solver/{Options,ExitStatus,IterationInfo}.java`
  - `.../autodiff/{Variable,VariableMatrix,VariablePool,...}.java`
  - JNI in `wpimath/src/main/native/cpp/jni/optimization/ProblemJNI.cpp` and `jni/autodiff/*`.
  - WPILib's own tests solve full problems through it: `DifferentialDriveProblemTest.java`,
    `CartPoleOCPTest.java` and `CurrentManagerTest.java` under
    `wpimath/src/test/java/org/wpilib/math/optimization/`.
- [source] Things a rejoin planner needs from the API:
  - `Problem.solve(Options)` takes `tolerance`, `maxIterations` and **`timeout`** (wall-clock
    seconds) (`Problem.java:239`, `Options.java:9–16`).
  - `addCallback(Predicate<IterationInfo>)` returns true to stop early (`Problem.java:259`).
  - `Variable.setValue` sets the initial guess, which is the only warm start an interior-point
    solve takes.
- [measured] The pinned build's artifacts carry all of it:
  - `wpimath-java-2027.0.0-alpha-8-210-gafecc1194.jar` contains `org/wpilib/math/optimization/Problem.class`
    and `OCP.class`.
  - The `linuxsystemcore` zip's `libwpimathjni.so` (ELF aarch64) exports
    `Java_org_wpilib_math_optimization_ProblemJNI_solve` and the rest of `ProblemJNI`.
  - `libwpimath.so` exports 1041 `slp::` symbols.
  - Both came from the Gradle cache this repo resolves.
- [measured] The benchmark below loaded those exact `.so` files on the bench SystemCore and solved.

### 2.2 TrajoptLib and Choreo artifacts

- [source] TrajoptLib (`Choreo/trajoptlib`) is a C++ library with a Rust FFI (`src/lib.rs`,
  `src/rust_ffi.cpp`). It has no Java or JNI binding, and Choreo publishes no vendordep or Maven
  artifact for it. Its CI builds Windows x86_64/aarch64, macOS universal and Linux x86_64
  (`.github/workflows/trajoptlib.yml:16–27`), but **not Linux aarch64**.
- [source] Choreo's app workflow does build Linux aarch64 (`choreo.yml:37–39`, `ubuntu-26.04-arm`).
  The `v2027.0.0-alpha-3` release ships `Choreo-…-Linux-aarch64-standalone.zip` with
  `choreo-cli` inside. So TrajoptLib compiles for aarch64 Linux as part of the Rust build.
- [measured] That stock `choreo-cli` runs on the bench SystemCore unmodified. It is
  dynamically linked against glibc and the box has glibc 2.42. It generated both repo paths (§3.2).
- [source] Sleipnir's own CI builds and tests Linux aarch64 (`.github/workflows/cpp.yml:25–26`).
- [source] Choreo `main` pins a newer Sleipnir from `calcmogul/Sleipnir` at `a4acb0a0`
  (`trajoptlib/CMakeLists.txt:73–76`), not WPILib's `v0.6.6`. The alpha-3 release notes say it
  "has some optimizer performance improvements". [inferred] So WPILib's Sleipnir may be slower per
  iteration than the one in the Choreo build; not measured head to head.

### 2.3 How TrajoptLib fits a "current state to a point on the path" problem

[source] Read from `trajoptlib/src/swerve_trajectory_generator.cpp` and
`include/trajopt/path/path_builder.hpp` at `96db2ec`.

- **The formulation is what we would want.** Per sample it has pose (cos θ, sin θ), velocity,
  acceleration and **per-module force `Fx, Fy`**. The constraints are:
  - wheel speed `‖v_wheel‖² ≤ v_max²` (line 259);
  - wheel force `‖F‖² ≤ min(τ_max/r, μmg/4)²` (lines 262–278);
  - `ΣF = ma` and `Στ = Jα`;
  - constant-acceleration integration between samples.

  It minimises total time (line 178) to tolerance `1e-4` (line 338). The solution carries `Fx/Fy`,
  the wheel force our follower already feeds forward.
- **There is no initial-velocity equality.** Waypoint constraints are pose, translation, velocity
  direction, max velocity magnitude, max angular velocity, max acceleration, point-at and
  keep-in/keep-out regions (`path_builder.hpp:104–243`). A robot moving at 1 m/s sideways cannot be
  stated as the start state, only "pointing this way" plus "no faster than".
- **The initial guess assumes rest.** `apply_initial_guess` sets `vx[0] = vy[0] = ω[0] = 0` and
  derives later velocities from the guessed poses (lines 358–392). The method is `private`
  (`swerve_trajectory_generator.hpp:255`). The public surface takes only guess *points* per segment
  (`sgmt_initial_guess_points`), so the last solution cannot be passed back as a warm start.
- [inferred] Using TrajoptLib for a rejoin would therefore mean building a C++ JNI shim for
  aarch64 and patching in a full initial-state constraint and a warm-start entry point. Writing
  the same formulation against WPILib's Java `Problem` needs none of that, and is what §3.3
  measures. It would not have the fork's motor model unless that block were ported too.

---

## 3. Solve time

### 3.1 Published numbers

[source] The only published Sleipnir benchmarks are in `Sleipnir/benchmarks/README.md`: flywheel,
double-integrator and cart-pole problems on an AMD Ryzen 7 7840U against CasADi/Ipopt. Nothing
covers a swerve problem, and nothing covers a Pi or any aarch64 board. Choreo publishes no solve
times. I found no published SystemCore or Pi 5 trajectory-optimisation timing.

### 3.2 Stock Choreo on the repo's own paths [measured]

Stock `choreo-cli` `v2027.0.0-alpha-3` (macOS-aarch64 and Linux-aarch64 standalone zips) ran
`--generate` on copies of `2027beta.chor` with the `motorModel` block removed, since stock
Choreo has no motor model. Times are the solver's own profiler (`solver` row), with the CLI's
diagnostics printing on. There were three runs on the SystemCore, and the spread is shown.

| Path | Decision vars | Mac: time / iterations | SystemCore: time / iterations | Per iteration, SC vs Mac |
| --- | --- | --- | --- | --- |
| `StraightAhead` (3 m, 27 samples) | 513 | 25.1 ms / 36 | 101.6–103.3 ms / 36 | 2.7 vs 0.68 ms (4x) |
| `SweepLeft` (66 samples) | 1254 | 121.3 ms / 76 | 2857–2905 ms / 145 | 19.6 vs 1.56 ms (13x) |

The iteration count for `SweepLeft` differs between the machines. Sleipnir's benchmark README says
a nonconvex problem's iteration count can change with floating-point rounding.

### 3.3 A rejoin problem through WPILib's Java API [measured]

**Harness.** [`rejoin-bench/RejoinBench.java`](rejoin-bench/RejoinBench.java) writes TrajoptLib's
swerve formulation (§2.3) against `org.wpilib.math.optimization.Problem`:

- State is x, y, θ, vx, vy, ω. Decision variables are ax, ay, α and four module `Fx, Fy` per
  sample, with one shared `dt` bounded to [0, 0.1] s.
- Initial state = the measured state (all six components). Final state = the path sample (all six).
- The objective is minimum time, to tolerance `1e-4` as Choreo uses.
- Differences from TrajoptLib: θ is one variable with `sin`/`cos`, not a (cos, sin) pair, and there
  is no motor model and no obstacles.
- Robot numbers are `2027beta.chor`'s:
  - mass 56.70 kg, J 5.5 kg·m², modules ±0.269875 m, r 0.0508 m, gearing 5.2734;
  - wheel speed limit 6.844 m/s (6784 RPM ÷ gearing × r);
  - wheel force limit 106.3 N (1.0237 N·m × gearing ÷ r, below μmg/4 = 208 N).

**Cases.** The target is a path sample at (2, 0), heading 0, moving +x at 2 m/s. The starts are:

- **knocked**: (1.0, −0.8), θ 0.3 rad, moving (0, −1) m/s, ω 0.5 rad/s, so 1.28 m off and still
  moving away;
- **at rest**: (1.0, −1.0), 1.41 m off;
- **far**: (0.5, −1.5), θ −0.6, moving (0.5, −0.5) m/s, 2.12 m off.

"Cold" starts from a straight-line guess. "Warm" re-solves the same case with the start moved
2 cm/1 cm, seeded from the cold solution, to stand in for a re-plan 20 ms later. Times are the
`solve()` call; building the expression graph in Java adds 0.1–0.4 ms on the Mac and 1–5 ms on
the SystemCore. Medians are of 9 runs (15 for N = 8 and 10), with the maximum in brackets. Five
untimed solves warmed the JIT first. All solves returned `SUCCESS` unless noted. The rejoin
durations came out as 0.85 s (knocked), 0.76 s (at rest) and 0.99 s (far), with peak wheel force
at the 106 N limit.

**Machines.**

- **Mac:** Apple-silicon Mac (18 cores reported to the JVM), macOS, Temurin 25.0.3, natives from the `osxuniversal` zips.
- **SystemCore:** the bench box in the versions table, with the natives from the `linuxsystemcore`
  zips. **`robot.service` was running throughout**: its JVM used about 25 % of one core and the load
  average was 2–3. The benchmark ran at normal priority in a throwaway `/tmp` directory.

| Case | N | Mac cold (iters) | Mac warm (iters) | SystemCore cold | SystemCore warm |
| --- | --- | --- | --- | --- | --- |
| knocked | 10 | – | – | 44.8 ms (53.8) | 21.9 ms (38.2) |
| knocked | 15 | 5.3 ms (32) | 3.7 ms (21) | 59.4–59.8 ms (79.4) | 40.9–42.4 ms (48.4) |
| knocked | 25 | 10.1 ms (38) | 6.2 ms (22) | 122 ms (155) | 74 ms (84) |
| knocked | 40 | 14.1 ms (33) | 10.1 ms (23) | 223 ms (232) | 164 ms (172) |
| at rest | 8 | – | – | 19.1 ms (20.5) | 15.4 ms (17.6) |
| at rest | 10 | – | – | 28.3 ms (30.6) | 25.3 ms (26.5) |
| at rest | 15 | 3.6 ms (21) | 3.4 ms (19) | 40.0–43.1 ms (47.1) | 40.6–46.0 ms (53.9) |
| at rest | 25 | 6.2 ms (22) | 5.6 ms (20) | 93 ms (97) | 85 ms (91) |
| far | 10 | – | – | 29.5 ms (56.0) | 21.8 ms (42.5) |
| far | 15 | 5.3 ms (33) | 3.3 ms (19) | 65.7–67.8 ms (116.7) | 39.8–40.3 ms (73.8) |
| far | 25 | 8.2 ms (29) | 6.2 ms (22) | 183 ms (225) | 143 ms (173) |
| far | 40 | 12.3 ms (27) | 10.0 ms (22) | 208 ms (369) | 171 ms (191) |

Iteration counts are from one extra counted solve per row. Each machine reported the same counts
for every row both ran.

**Failure mode.** At N = 8 the knocked and far cases returned `LOCALLY_INFEASIBLE`: 8 × 0.1 s
cannot cover 0.85 s or 0.99 s. They took 607 and 491 iterations and **650 and 573 ms** cold, and
333 and 1145 ms warm, on the SystemCore. A problem posed wrong costs ten times a solved one before
it says so.

**Warm start** saves a third of the iterations when the robot is moving (32 → 21, 33 → 19) and
almost nothing from rest. [inferred] That fits an interior-point method, which does not reuse its
barrier state across solves.

### 3.4 What the numbers mean [inferred]

- The loop runs at 5 ms (`Constants.LOOP_PERIOD`), so a solve cannot sit in it. It would run on its
  own thread, and the follower would keep holding (or P-returning) until a plan arrives.
- At N = 10–15 the SystemCore answers in 20–70 ms median, with 120 ms the worst seen. A robot
  still moving at 1–2 m/s covers 4–14 cm in that time. So the problem should start from the state
  predicted one solve time ahead, not the state measured when it was posed.
- Ten samples over a 0.8–1.0 s rejoin is about 0.1 s per sample. The planned wheel forces would
  then be piecewise constant over 100 ms, about 20 follower loops, coarser than the Choreo paths'
  `targetDt`.
- The fork's motor model made offline solves about three times slower (`choreo.md` §8). If the same
  held here, a model-aware rejoin at N = 15 would be 120–200 ms on the SystemCore, outside the
  budget. Not measured.
- The ratio between the two machines varies with problem size (4x to 13x per iteration, §3.2),
  so a Mac number does not predict a SystemCore number.

---

## 4. Lighter options, and what each gives up

| Option | Starts from the measured velocity? | Ends at the path's velocity? | Wheel force | Drive limits it respects | Obstacles | Cost on the SystemCore |
| --- | --- | --- | --- | --- | --- | --- |
| P-return (today) | No (P on position only) | No (arrives at whatever P gives near 0.10 m) | None | Velocity cap only | No | None |
| P-return + acceleration limit | Yes, if slewed from the measured velocity | No | None, or `quarterMassForce` | Speed and one scalar acceleration | No | None |
| Seeded trapezoid (`DriveToPoseController`) | Yes (seeded, ADR 0021) | No: goal velocity is 0 | `quarterMassForce` | Speed and one scalar acceleration per axis | No | None |
| WPILib spline + parameterizer | Only along the start tangent, as a scalar | Yes, as a scalar along the end tangent | None | Speed, scalar acceleration, wheel speed, centripetal | No | 0.17–0.37 ms median [measured] |
| Re-timing along the existing path | n/a: does not leave the path | n/a | Could recompute | Whatever the re-timer models | n/a | Small |
| PathPlanner AD\* + its generator | Yes (module states from current speeds) | Goal end state, scalar | Yes, from its own model | Torque–speed curve with current limit, friction | Grid obstacles | Own thread; not measured here |
| Sleipnir OCP on the robot | Yes, full state | Yes, full state | Yes, solved per module | Wheel speed and force (and the fork's model, if ported) | Only if posed as constraints | 20–70 ms median [measured] |

### 4.1 WPILib 2027's trajectory generation [source, allwpilib `afecc1194`]

- **What it is.** `DrivetrainSplineTrajectoryGenerator.generate(Pose2d start, List<Translation2d>,
  Pose2d end, TrajectoryConfig)` fits clamped cubic splines and calls
  `DrivetrainSplineTrajectoryParameterizer`. That is 254's 2018 forward/backward pass (MIT header
  in the file). `TrajectoryConfig` carries a scalar `startVelocity`, `endVelocity`, max velocity,
  max acceleration and `TrajectoryConstraint`s. The swerve-relevant constraints are
  `SwerveDriveKinematicsConstraint` (wheel speed only), `CentripetalAccelerationConstraint`,
  `MaxVelocityConstraint` and the region constraints.
- **The output fits our follower, but its heading is the tangent.** `DrivetrainSplineSample
  extends HolonomicSample`, so the follower could sample it. But the sample builds its velocity as
  `new ChassisVelocities(velocity, 0.0, velocity * curvature).toFieldRelative(pose.getRotation())`
  (`DrivetrainSplineSample.java:37`). The pose's rotation is the spline's tangent and ω = vκ: it
  is a differential-drive trajectory. A swerve rejoin would have to override heading with a
  separate profile.
- **It does not model forces.** No constraint models force, torque or current for a swerve; the
  only voltage constraint is `DifferentialDriveVoltageConstraint`.
- **The start velocity must lie along the curve.** It is one signed scalar along the start tangent
  (`DrivetrainSplineTrajectoryGenerator.java:103`). A robot knocked sideways at 1 m/s must either
  start the spline pointing the way it is sliding, which makes a hook (the "knocked" case below
  took 1.15 s against the OCP's 0.85 s), or start pointing at the target and leave the mismatch to
  feedback.
- [measured] Timing: `rejoin-bench/SplineBench.java`, the same three cases, max 6 m/s, 4 m/s²,
  wheel speed 6.84 m/s, centripetal 4 m/s², end speed 2 m/s, 2000 runs each:

  | Case | Mac median | SystemCore median / p99 / max | Duration |
  | --- | --- | --- | --- |
  | knocked (tangent along the slide) | 45 µs | 368 µs / 5.7 ms / 126 ms | 1.15 s |
  | at rest | 17 µs | 172 µs / 0.63 ms / 6.8 ms | 1.05 s |
  | far | 20 µs | 179 µs / 0.71 ms / 10.6 ms | 1.13 s |

  [inferred] The maxima are probably JIT or GC; which runs they were was not logged. On a loop
  thread a single 126 ms one would be a 25-loop stall.

### 4.2 Time-optimal re-timing along the existing path

[source] PathPlanner's generator is this kind of algorithm, along a fixed geometric path.
`forwardAccelPass` (`PathPlannerTrajectory.java:322` at `v2026.1.2`) does the following per
module:

- takes the motor's current at the previous wheel speed from `DCMotor.getCurrent`, capped at
  `driveCurrentLimit` (line 341);
- turns it into torque less `torqueLoss`, capped at friction;
- sums the module forces into a chassis acceleration.

A backward pass mirrors it. The trajectory carries per-module `DriveFeedforwards` (force, torque
current, and x/y force; line 190).

[inferred] Re-timing answers "how fast can we go along this curve", not "how do we get back to it".
It does not help while the robot is off the path. It is the right tool *after* the rejoin, for
bringing the clock back up to the plan's speed, which is #217's problem.

### 4.3 A short spline or trapezoid, and an acceleration-limited P-return

[source] The repo already has the trapezoid: `DriveToPoseController` (ADR 0021) runs one
`TrapezoidProfile` on distance and one on heading, seeded from the measured velocity. It hands each
wheel `quarterMassForce` (`Drive.java:403–407`), 6328's form (`DriveToPose.java` at
`RobotCode2025Public` `0e9f83e07`, lines 266–289).

[inferred] Pointed at the frozen sample, it gives the paused return the acceleration limit it
lacks, at no compute cost. What it gives up:

- **The rejoin velocity.** Its goal state is `(0, 0)`, so the robot arrives stopped at a sample
  the plan passes at speed, and the clock restarts into a step of feedforward (#217).
- **The planned wheel forces.** It uses one scalar acceleration limit on the distance axis, not
  per-wheel forces, so it cannot use the corner wheels' spare force while it rotates.
- **The field.**

Re-aiming the profile at a target that moves along the path is no longer a trapezoid problem.
That is what the spline or the OCP is for.

### 4.4 PathPlanner's on-the-fly pathfinding (AD\*) [source, `v2026.1.2`]

How `LocalADStar` and `PathfindingCommand` work:

- **The grid.** `LocalADStar` is a grid Anytime Dynamic A\* on a background daemon thread
  (`LocalADStar.java:67`, "ADStar Planning Thread"). Cells default to 0.2 m (`:32`), loaded from
  `deploy/pathplanner/navgrid.json` (`:77`). The inflation factor starts at ε = 2.5 (`:27`) and
  steps down by 0.5 as time allows. `setDynamicObstacles` takes bounding boxes and the current
  robot position, and flags a replan if the current path crosses one (`:216–250`).
- **From cells to a path.** The cell path is shortened by line-of-sight (`walkable`). Each corner
  becomes a pair of Bézier anchors at 80 % of the way along the adjoining segments
  (`SMOOTHING_ANCHOR_PCT`, `:26`, `createWaypoints` `:389–445`). The result is a
  `PathPlannerPath`, which is then timed by the generator in §4.2.
- **Starting from the robot's state.** `PathfindingCommand` builds the trajectory with
  `new PathPlannerTrajectory(currentPath, currentSpeeds, currentPose.getRotation(), robotConfig)`,
  seeding the module states from the robot's current speeds. When a new path arrives it finds the
  two states nearest the robot and starts sampling from the interpolated time between them
  (`PathfindingCommand.java:306–341`). It stops taking new paths within 2.0 m of the goal (`:292`).
- **Where it ends.** AD\* plans to a point, the goal, with a scalar end velocity. It does not plan
  back onto an existing path.

**What it gives up against Choreo.** The geometry is grid-and-Bézier, not optimised, and the
timing is along that fixed curve. Heading comes from rotation targets, not from the dynamics. The
force model is PathPlanner's own (torque–speed and current limit) and is not checked against ours.

**Can we use it?** The `2027` branch is updated to WPILib alpha-7 (`79199a7`) but is still
Commands v2 (`org.wpilib.command2`, `FollowPathCommand.java:18–20`). The year-gate and v2/v3 issues
in `choreo.md` §1 and §3 apply. `LocalADStar` itself has no command dependency and could be read
as a reference algorithm.

---

## 5. Where to rejoin

[source] What existing code does:

| Code | Rejoin target | Source |
| --- | --- | --- |
| This repo | The frozen sample; the clock restarts under 0.10 m and never skips ahead | `HolonomicPathFollower.java`, ADR 0011 |
| 2053 `ResilientFollowPathCommand` | The frozen sample, but the clock is force-resumed after 2 s | `Robot2026` `ResilientFollowPathCommand.java:245–274` |
| PathPlanner 2024 dynamic replanning | Takes the nearest path point to *the robot plus half its stopping distance along its velocity*, then joins at the first point **ahead of it by that same distance**. A cubic Bézier joins there, tangent to the path, and the rest of the path follows. It triggered at 1.0 m total error or a 0.25 m jump in one loop | `PathPlannerPath.replan`, `FollowPathCommand.java:142–153`, `ReplanningConfig` defaults, all at `v2024.1.5` |
| PathPlanner 2025+ | Replanning removed ("Paths will now only re-generate if they do not have a starting state or the robot does not match the starting state") | PR [#714](https://github.com/mjansen4857/pathplanner/pull/714), `90b8a39`, first in `v2025.0.0-beta-1` |
| PathPlanner `PathfindingCommand` | When a new path arrives, starts sampling at the time of the nearest point to the robot | `PathfindingCommand.java:306–341` (`v2026.1.2`) |
| 6328 2025 | No runtime rejoin. TrajoptLib-backed paths are generated **at build time** by `GenerateTrajectories` through a local gRPC `VehicleTrajectoryService` | `RobotCode2025Public` `GenerateTrajectories.java`, `build.gradle:101–106` |

What each choice gives [inferred]:

- **Frozen sample.** It never skips path, so nothing is cut and an event or keep-in region along
  the path is still honoured. But if the knock was along the path, the robot has to go back. ADR
  0011 chose this on purpose: a clock that runs on lets P cut the corner.
- **Nearest point.** Shorter. On a path that crosses itself (`FigureEight`), the nearest point can
  be on the wrong lobe, so the search has to be windowed in path time round the frozen sample.
- **A point ahead.** This is the only target a robot can reach *moving at the path's speed*, and
  that removes most of #217's resume step. How far ahead should depend on the rejoin's own
  duration: ahead by about the time the rejoin takes, so the plan's clock and the robot arrive
  together. With an OCP, that becomes a small search: solve for two or three candidate path times
  and keep the one with the least lateness, `T_rejoin − (t_candidate − t_frozen)`. Each candidate
  is another 20–70 ms solve, so they would run in sequence across loops, or the search would be
  limited to one.

---

## 6. Obstacles

[source] How the existing tools represent obstacles:

- **Choreo:** analytic constraints on the robot's bumper corners. `KeepInCircle`,
  `KeepInRectangle`, `KeepInLane` and `KeepOutCircle` (`src-core/src/spec/trajectory.rs:152–160`)
  map to TrajoptLib's `wpt_/sgmt_keep_in_circle`, `keep_in_polygon`, `keep_in_lane` and
  `keep_out_circle` (`path_builder.hpp:181–243, 321–385`). They are nonconvex point-to-point and
  point-to-line constraints in the NLP.
- **PathPlanner:** a static occupancy grid (`navgrid.json`, 0.2 m cells) plus runtime bounding-box
  obstacles (§4.4).
- **This repo:** `src/main/deploy/field/2026-rebuilt-collision.json` is a 3D collision model of the
  whole field, generated from FIRST's STEP by `tools/field-collision` for the simulator (ADR 0016).
  It has 1145 shapes: 856 convex hulls, 281 boxes and 8 cylinders. Nothing turns it into 2D
  keep-outs today.

[inferred] What a rejoin would need:

- **Walls.** The field perimeter, less the bumper's half-diagonal. These are linear bounds on x and
  y, cheap in any of the options above, and the only obstacle a 1–2 m rejoin is likely to hit
  near an auto's start.
- **Fixed field elements at bumper height.** Slicing the collision model at 0.04–0.17 m
  (`BUMPER_BOTTOM` 1.625 in to its top at 6.625 in) into 2D polygons would give them. In the OCP each one
  is a nonconvex keep-out that adds constraints and local minima and makes the slow-failure case in
  §3.3 more likely. A rejoin path should normally lie in the corridor the Choreo path already
  cleared, so a `KeepInLane`-style corridor round the original path may be cheaper than modelling
  elements.
- **Robots.** The thing that knocked us is the likeliest obstacle, and nothing on this robot tracks
  other robots. No option has that input.

The 2027 game is not known, so no field geometry exists to test against yet. Obstacle awareness is
not worth building at this stage beyond the walls.

---

## 7. Recommendation

**Keep the P-return for now, and fix its two cheap weaknesses.**

1. **Give the paused return an acceleration limit**, seeded from the measured velocity: either a
   slew on the commanded field velocity or `DriveToPoseController`'s distance profile aimed at the
   held sample. With `quarterMassForce` as its wheel force, as drive-to-pose has. This removes
   "charges back at saturation" at no compute cost.
2. **Clamp the return inside the field walls.** This is a linear check on the command.

**Replan on the robot only if logs show it matters.** What would justify it: paused time per auto
in real matches, or rejoin overshoot that #217's ramp cannot absorb. If it comes to that, use
WPILib's own Sleipnir (`org.wpilib.math.optimization.Problem`), not Choreo or TrajoptLib:

- run it on a background thread, posed from the state predicted one solve time ahead;
- use N ≈ 10–15 samples and a full-state end constraint at a sample ahead of the frozen one (§5);
- use the §3.3 formulation, which outputs per-module force in the form the follower already uses;
- set `Options.timeout` to about 100 ms and fall back to the P-return on timeout or any
  non-success status.

What is already established and what is not:

- **Established [measured]:** it builds, loads and solves on the SystemCore within the issue's
  budget, with no new dependency.
- **Not established:**
  - whether it stays inside the budget with the fork's motor model;
  - with the robot code doing real work alongside it;
  - with the JIT cold at enable.

---

## 8. Open questions

- **The motor model's cost on the SystemCore.** Port the fork's `motorModel` constraints into the
  Java formulation and time it. `choreo.md` §8 measured about 3x offline.
- **Contention.** Time the solve with the follower running a path on the same JVM, and with a
  cold JIT in the first seconds of auto. The numbers here were taken beside an idle robot program.
  Whether the solver thread should be pinned away from the loop thread is unmeasured.
- **Native memory and threads.** `VariablePool` is thread-local (`VariablePool.java:24`), and every
  `Problem` and `Variable` holds native memory until closed. A solver thread must close each
  problem. Whether two problems can solve concurrently on different threads was not tested.
- **WPILib's Sleipnir against Choreo's.** Choreo pins a newer Sleipnir and claims optimizer
  speedups. A C++ build of the same rejoin against both was not done.
- **How often knocks happen, and what they cost.** Nothing has been driven on a chassis. The match
  logs in `robot2026-match-logs.md` are from another robot and code base.
- **Picking the rejoin point** (§5): the lateness search is a proposal, untested in simulation.

---

## Sources

- This repo at `364e2cf`:
  - `src/main/java/first/robot/{HolonomicPathFollower,DriveToPoseController,DriveConstants,Constants,FieldConstants}.java`
  - `src/main/java/first/robot/mechanisms/Drive.java`
  - `src/main/deploy/choreo/{2027beta.chor,StraightAhead.traj,SweepLeft.traj}`
  - `src/main/deploy/field/2026-rebuilt-collision.json`
  - ADRs 0011, 0019, 0021; `docs/research/{choreo,systemcore-deploy,loop-rate}.md`.
- allwpilib `afecc1194`:
  - `upstream_utils/sleipnir.py`
  - `wpimath/src/main/java/org/wpilib/math/optimization/{Problem,OCP,Constraints}.java`
  - `wpimath/src/main/java/org/wpilib/math/optimization/solver/Options.java`
  - `wpimath/src/main/java/org/wpilib/math/autodiff/{Variable,VariablePool}.java`
  - `wpimath/src/main/native/cpp/jni/optimization/ProblemJNI.cpp`
  - `wpimath/src/main/java/org/wpilib/math/trajectory/{DrivetrainSplineTrajectoryGenerator,DrivetrainSplineTrajectoryParameterizer,DrivetrainSplineSample,TrajectoryConfig,Trajectory}.java`
  - `wpimath/src/main/java/org/wpilib/math/trajectory/constraint/*.java`
  - `wpimath/src/test/java/org/wpilib/math/optimization/*Test.java`
- Pinned artifacts, from the Gradle cache:
  - `org.wpilib.wpimath:wpimath-java:2027.0.0-alpha-8-210-gafecc1194`
  - `wpimath-cpp:…:linuxsystemcore` and `…:osxuniversal`
  - the same for `wpiutil`, `telemetry` and `tunables`.
- [SleipnirGroup/Choreo](https://github.com/SleipnirGroup/Choreo) `96db2ec`:
  - `trajoptlib/src/swerve_trajectory_generator.cpp`
  - `trajoptlib/include/trajopt/{swerve_trajectory_generator,path/path_builder}.hpp`
  - `trajoptlib/include/trajopt/constraint/*.hpp`
  - `trajoptlib/CMakeLists.txt`, `trajoptlib/src/lib.rs`
  - `.github/workflows/{trajoptlib,choreo}.yml`
  - `src-core/src/spec/trajectory.rs`
- [Choreo `v2027.0.0-alpha-3` release](https://github.com/SleipnirGroup/Choreo/releases/tag/v2027.0.0-alpha-3)
  (assets and notes).
- [SleipnirGroup/Sleipnir](https://github.com/SleipnirGroup/Sleipnir) `f997a04`: `README.md`,
  `benchmarks/README.md`, `.github/workflows/cpp.yml`.
- [mjansen4857/pathplanner](https://github.com/mjansen4857/pathplanner):
  - `v2026.1.2`:
    - `pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java`
    - `pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java`
    - `pathplannerlib/src/main/java/com/pathplanner/lib/trajectory/PathPlannerTrajectory.java`
    - `pathplannerlib/src/main/java/com/pathplanner/lib/controllers/PPHolonomicDriveController.java`
  - `v2024.1.5`:
    - `pathplannerlib/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java` (`replan`)
    - `pathplannerlib/src/main/java/com/pathplanner/lib/commands/FollowPathCommand.java`
    - `pathplannerlib/src/main/java/com/pathplanner/lib/util/ReplanningConfig.java`
  - [PR #714](https://github.com/mjansen4857/pathplanner/pull/714)
  - branch `2027` at `7fbd798`.
- [frc2053/Robot2026](https://github.com/frc2053/Robot2026/blob/main/src/main/java/frc/robot/commands/ResilientFollowPathCommand.java)
  `ResilientFollowPathCommand.java`.
- [Mechanical-Advantage/RobotCode2025Public](https://github.com/Mechanical-Advantage/RobotCode2025Public):
  - `src/main/java/org/littletonrobotics/frc2025/subsystems/drive/trajectory/GenerateTrajectories.java`
  - `trajectory_native/proto/VehicleTrajectoryService.proto`
  - `build.gradle`
  - `src/main/java/org/littletonrobotics/frc2025/commands/DriveToPose.java`
