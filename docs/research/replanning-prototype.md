# Replanning after a knock: prototype results

**Research for:** [Drew-Robotics/2027beta#219](https://github.com/Drew-Robotics/2027beta/issues/219), part of
[#218](https://github.com/Drew-Robotics/2027beta/issues/218)
**Date:** 2026-12-15

Builds on [`on-robot-replanning.md`](on-robot-replanning.md). The prototype code is on the unmerged
branch `prototype-219` and is not part of the robot code.

## Source and trust level

- **[measured]**: I ran it and read the number off the run. Machines and conditions are in §5.
- **[inferred]**: reasoning on top of the measurements. Treat it as a hypothesis.

---

## Verdict

**Don't build on-robot replanning yet.** [measured] It fails #218's bar on two of its three
conditions:

| Condition from #218 | Result |
| --- | --- |
| At least 0.3 s faster than the P-return on scenarios 1, 3 and 4 | **Met in simulation only when the plan arrives within 100 ms, and only partly on scenario 4.** Rejoin-ahead gains 1.02 s and 0.64 s on scenarios 1 and 3. On scenario 4 it gains 0.27 s at N ≤ 40, under the bar, and 0.43 s at N = 12. Give it the 0.3 s the SystemCore actually takes and the gain on scenarios 1 and 4 drops to zero (§2.3). |
| Never enters a keep-out | **Met by both rejoins in scenario 1. Replan-to-end fails.** Rejoin-frozen fails in the two sensitivity variants, by 1 mm. The P-return itself clips the keep-out by 7–14 mm. |
| Solves within 100 ms in the background on the SystemCore | **Not met.** With the `.traj`'s keep-out and the field walls, scenario 1's problems take 100–350 ms median on the SystemCore at 12 samples, with a worst case of 520 ms. At the 17–38 samples the desktop runs used, they take 220–850 ms when they succeed, and 10 of 14 hit the 1 s timeout. Without obstacle constraints the same problems take 25–75 ms (§3). |

**Strategy 2, the acceleration-limited P-return, does not win on its own merits either.**
[measured] Both variants are slower than the P-return on every knock: +0.67 to +5.4 s. Both hit the
3 s pause cap more often. They win only on the off-start case (scenario 3: −0.22 s and −0.50 s).
The research note recommended it to stop the return "charging back at saturation". That cost is
real, but the return's speed is what gets the robot back before the cap.

**What dominates the time lost is #217, not the return.** [measured] After every return, the
robot resumes from rest into a setpoint moving at speed. It falls 0.25 m behind within 0.1 s and
pauses again, several times over, and this burns most of the pause budget. Re-run this comparison
once #217's ramp merges.

**If replanning is revisited**, these are the three things that would have to change. [inferred]

1. Cheaper obstacle constraints. The keep-out circle is checked at every sample and at every interval midpoint, on 8 bumper points, and that costs 4–6×.
2. A solve that reliably fits the budget, so the plan does not start from a stale prediction.
3. Re-measuring after #217.

Rejoin-ahead is the variant to keep. Replan-to-end skips the rest of the path (FigureEight's loops)
and is the strategy that entered the keep-out.

---

## 1. What was built

All of it is in `src/test/java/first/robot/` on `prototype-219`.

- **`prototype/RejoinPlanner`**: the research note's `RejoinBench` formulation through WPILib's
  Sleipnir Java API. It has these additions:
  - **Keep-out circles**: each one is a constraint on 8 bumper points (corners and edge midpoints), at every sample and at every interval midpoint, with a 3 cm margin.
  - **Field walls**: a constraint on the 4 bumper corners at every sample.
  - **A seeded guess**: the path from the frozen sample to the target, offset by the start error, which fades out. Guess points inside a keep-out are pushed out radially.
  - **A sample count from the guessed duration**: N = ⌈1.6·T/0.1⌉, clamped to [10, 40]. A `MAX_SAMPLES` cap stretches the time-step bound to match.

  - **Stop points**: only implicitly. Both paths have them only at the first and last waypoints. Replan-to-end targets the end at rest, and rejoins never target the start.

  It has no repo imports, so it runs standalone on the SystemCore.
- **`prototype/RecoveringFollower`**: `HolonomicPathFollower`'s clock and pause (ADR 0011), with
  the paused behaviour swapped per strategy:
  - **`P_RETURN`**: today's code.
  - **`SLEW_RETURN`**: the P-return's command capped at √(2·0.8·a·d) so that it can stop, then slewed at a = 7 m/s² from the measured velocity, with `quarterMassForce` feedforward. A plain slew on the P command oscillated round the target.
  - **`DRIVE_TO_POSE_RETURN`**: `DriveToPoseController` aimed at the frozen sample, with 7 m/s² and 4.5 m/s. `DriveConstants.DRIVE_TO_POSE`'s own 3 m/s² needs 4.9 m to stop a robot knocked to 5.4 m/s.
  - **`REJOIN_FROZEN`, `REJOIN_AHEAD` and `REPLAN_TO_END`**: these plan once the pause is on and the error is at least 0.5 m or 15°.

  For the three planned strategies:

  1. The planner is posed from the state predicted one latency ahead, with the P-return rolled forward at the drive's acceleration limit. A start predicted inside a keep-out is not posed.
  2. The plan starts at that predicted time. A solve that fails, or takes longer than 100 ms on the desktop, is dropped. Up to 3 tries per path.
  3. While waiting, and after a failure, the robot P-returns.
  4. The plan is tracked with velocity, acceleration and per-module force feedforward plus the path's P gains, and is abandoned if the robot gets 0.5 m from it.
  5. At the plan's end the path clock is set to the target sample's time, and the path resumes.

  Rejoin-ahead targets frozen + latency + 0.3 s of *path time*. #219 asks for the *distance* the robot covers in the solve time plus 0.3 s. This version advances by the path's own progress over that time, not the robot's. Replan-to-end targets the path's end
  at rest.
- **`mechanisms/KnockScenariosTest`**: `PathFollowingTest`'s plant, with its 1 kHz onboard loops
  and its low centre of mass, plus the scenarios. It prints and writes the tables and dumps the
  scenario-1 problems for the SystemCore. `prototype/ReplaySolves` re-solves them.
- **`prototype/RejoinPlannerTest`**: the planner reaches a moving target's full state from the
  note's "knocked" case (0.85 s, matching the note) and keeps the bumper out of a circle in its
  path.

### Scenarios

| # | What | How |
| --- | --- | --- |
| 1 | 1 m shove on SweepLeft, toward the keep-out | 1592 N at the centre of mass for 0.5 s from t = 0.2 s, square to the path's velocity. Calibrated so the robot ends up 1.0 m further toward the circle than a clean run at the same instant. Distance from the path reads short there, because SweepLeft bends the way it is pushed. |
| 1b, 1c | The same shove at 0.35 s and 0.5 s | 1731 N and 1857 N. These knock the robot into the keep-out itself (242 and 309 loops before any recovery acts), so they are a sensitivity check. 0.2 s is the latest shove that doesn't. |
| 2 | 1 s hold-then-release | `PathFollowingTest.driveHeld`'s defender, from 0.4 s to 1.4 s. |
| 3 | Start 0.5 m and 20° off | Offset square to the first motion, toward the keep-out, turned +20°. |
| 4 | 1 m shove on FigureEight | 1198 N for 0.5 s from 2.3 s, to the left of travel. Calibrated on the worst distance from the path = 1.0 m, because lag round the curl projects onto the push direction. |

### Columns

- **Finish**: seconds from the path's start until `isFinished()` and not timed out. It is taken
  from a run with the pause cap and timeout margin lifted, so every strategy has a time.
- **TimedOut**: from a second run with ADR 0011's 3 s cap.
- **Worst off path**: the true pose against the planned polyline (`distanceFrom`).
- **Keep-out loops**: 5 ms loops in which the bumper square overlaps the circle.
  - *Knock*: loops before the recovery has once been clear of it. Recovery starts once the knock has ended and the robot has stopped moving away from the setpoint.
  - *Recovery*: loops after that point.
  - *Depth*: the worst penetration during recovery.
- **Solve times**: each posed problem that succeeded, re-solved 15 times on a warm JVM.

---

## 2. Results [measured]

### 2.1 Every strategy, 100 ms latency, N ≤ 40

| Scenario | Strategy | Finish (s) | vs P-return (s) | Worst off path (m) | Keep-out loops: knock / recovery (depth m) | TimedOut (3 s cap) | Plans used / posed | Desktop solve median / worst (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0a. SweepLeft clean | any | 1.95 | — | 0.02 | 0 / 0 | false | — | — |
| 1. SweepLeft shove at 0.2 s | P_RETURN | 4.24 | — | 1.65 | 0 / 9 (0.007) | false | — | — |
| 1. SweepLeft shove at 0.2 s | SLEW_RETURN | 5.86 | +1.62 | 1.09 | 0 / 17 (0.006) | true | — | — |
| 1. SweepLeft shove at 0.2 s | DRIVE_TO_POSE_RETURN | 5.02 | +0.78 | 2.02 | 81 / 0 | false | — | — |
| 1. SweepLeft shove at 0.2 s | REJOIN_FROZEN | 3.62 | −0.62 | 1.25 | 0 / 0 | false | 1 / 1 | 11.3 / 13.5 |
| 1. SweepLeft shove at 0.2 s | REJOIN_AHEAD | 3.21 | **−1.02** | 1.24 | 0 / 0 | false | 1 / 1 | 27.7 / 30.1 |
| 1. SweepLeft shove at 0.2 s | REPLAN_TO_END | 3.82 | −0.41 | 1.27 | 0 / 21 (0.019) | false | 2 / 2 | 68.2 / 72.3 |
| 1b. shove at 0.35 s | P_RETURN | 4.68 | — | 1.45 | 242 / 0 | false | — | — |
| 1b. shove at 0.35 s | SLEW_RETURN | 6.17 | +1.49 | 0.82 | 112 / 19 (0.008) | true | — | — |
| 1b. shove at 0.35 s | DRIVE_TO_POSE_RETURN | 5.70 | +1.02 | 1.36 | 285 / 0 | true | — | — |
| 1b. shove at 0.35 s | REJOIN_FROZEN | 4.94 | +0.26 | 1.45 | 242 / 4 (0.001) | false | 1 / 2 | 68.9 / 71.3 |
| 1b. shove at 0.35 s | REJOIN_AHEAD | 4.09 | −0.59 | 1.45 | 242 / 0 | false | 1 / 2 | 78.6 / 82.8 |
| 1b. shove at 0.35 s | REPLAN_TO_END | 8.18 | +3.50 | 0.99 | 218 / 66 (0.031) | true | 3 / 3 | 71.0 / 99.1 |
| 1c. shove at 0.5 s | P_RETURN | 4.79 | — | 0.68 | 309 / 0 | false | — | — |
| 1c. shove at 0.5 s | SLEW_RETURN | 6.22 | +1.43 | 0.83 | 50 / 0 | true | — | — |
| 1c. shove at 0.5 s | DRIVE_TO_POSE_RETURN | 5.87 | +1.07 | 1.22 | 78 / 98 (0.349) | true | — | — |
| 1c. shove at 0.5 s | REJOIN_FROZEN | 5.38 | +0.59 | 0.68 | 309 / 3 (0.001) | true | 1 / 1 | 30.7 / 32.0 |
| 1c. shove at 0.5 s | REJOIN_AHEAD | 4.90 | +0.10 | 0.68 | 309 / 0 | false | 1 / 1 | 51.8 / 53.3 |
| 1c. shove at 0.5 s | REPLAN_TO_END | 4.94 | +0.15 | 0.68 | 309 / 0 | true | 1 / 1 | 64.1 / 66.1 |
| 2. SweepLeft 1 s hold | P_RETURN | 3.71 | — | 0.03 | 0 / 0 | false | — | — |
| 2. SweepLeft 1 s hold | SLEW_RETURN | 5.94 | +2.23 | 0.04 | 0 / 23 (0.006) | true | — | — |
| 2. SweepLeft 1 s hold | DRIVE_TO_POSE_RETURN | 4.54 | +0.83 | 0.03 | 0 / 10 (0.005) | false | — | — |
| 2. SweepLeft 1 s hold | REJOIN_FROZEN | 3.71 | +0.00 | 0.03 | 0 / 0 | false | 0 / 3 | none succeeded |
| 2. SweepLeft 1 s hold | REJOIN_AHEAD | 3.71 | +0.00 | 0.03 | 0 / 0 | false | 1 / 1 | 45.8 / 48.2 |
| 2. SweepLeft 1 s hold | REPLAN_TO_END | 3.71 | +0.00 | 0.03 | 0 / 0 | false | 1 / 1 | 67.3 / 68.7 |
| 3. SweepLeft start 0.5 m, 20° | P_RETURN | 2.79 | — | 0.50 | 0 / 13 (0.014) | false | — | — |
| 3. SweepLeft start 0.5 m, 20° | SLEW_RETURN | 2.57 | −0.22 | 0.50 | 0 / 0 | false | — | — |
| 3. SweepLeft start 0.5 m, 20° | DRIVE_TO_POSE_RETURN | 2.29 | −0.50 | 0.50 | 0 / 0 | false | — | — |
| 3. SweepLeft start 0.5 m, 20° | REJOIN_FROZEN | 2.45 | −0.34 | 0.50 | 0 / 0 | false | 1 / 1 | 21.3 / 22.2 |
| 3. SweepLeft start 0.5 m, 20° | REJOIN_AHEAD | 2.15 | **−0.64** | 0.50 | 0 / 0 | false | 1 / 1 | 52.4 / 54.6 |
| 3. SweepLeft start 0.5 m, 20° | REPLAN_TO_END | 2.30 | −0.49 | 0.50 | 0 / 0 | false | 1 / 1 | 61.5 / 63.8 |
| 0b. FigureEight clean | any | 5.97 | — | 0.04 | 0 / 0 | false | — | — |
| 4. FigureEight shove | P_RETURN | 7.70 | — | 1.00 | — | false | — | — |
| 4. FigureEight shove | SLEW_RETURN | 13.09 | +5.39 | 0.74 | — | true | — | — |
| 4. FigureEight shove | DRIVE_TO_POSE_RETURN | 8.37 | +0.67 | 0.90 | — | false | — | — |
| 4. FigureEight shove | REJOIN_FROZEN | 7.33 | −0.37 | 0.72 | — | false | 1 / 1 | 9.4 / 10.1 |
| 4. FigureEight shove | REJOIN_AHEAD | 7.43 | −0.27 | 0.79 | — | false | 2 / 3 | 36.2 / 37.3 |
| 4. FigureEight shove | REPLAN_TO_END | 4.64 | −3.05 | 0.77 | — | false | 2 / 2 | 37.4 / 38.9 |

No run went past the field walls.

What the table shows:

- **Rejoin-ahead beats rejoin-frozen** everywhere it matters (scenario 1: −1.02 against −0.62).
  The frozen target is a sample the path passes at speed. A robot that starts near it but behind
  it, as in the hold, has to back off to run up, and no frozen solve succeeded in scenario 2
  (`TIMEOUT` and `LOCALLY_INFEASIBLE`).
- **Replan-to-end** is the only planned strategy that entered the keep-out during recovery (21
  loops in scenario 1, 66 in 1b). Its −3.05 s on FigureEight is the robot skipping the rest of the
  figure eight. It also times out at the cap often, because plan time counts as paused time.
- **The gains depend on where the knock lands.** Scenario 1's −1.02 s becomes −0.59 s at 0.35 s and
  +0.10 s at 0.5 s, the shove that knocks the robot into the keep-out itself.
- **The baseline clips the keep-out** by 7–14 mm in scenarios 1 and 3, on a straight P line to the
  frozen sample. The planners, which carry the circle as a constraint, did not.
- **The hold (scenario 2) changes nothing for any planned strategy.** The robot is never more than
  0.5 m off, so nothing triggers a plan except the occasional 15° heading error. Where one was
  used, it made no difference.

### 2.2 Capped at 12 samples, 100 ms latency

To see whether a smaller problem keeps the gain. The planned strategies only:

| Scenario | REJOIN_FROZEN | REJOIN_AHEAD | REPLAN_TO_END | Desktop solve median, ms (F / A / E) |
| --- | --- | --- | --- | --- |
| 1 | −0.62 | **−1.02** | −0.44, 13 recovery keep-out loops (0.014) | 7.8 / 12.7 / 17.9 |
| 1b | +0.26, 4 loops (0.001) | −0.59 | +3.17, TimedOut | 14.4 / 17.4 / 22.8 |
| 1c | +0.59, TimedOut, 4 loops (0.001) | +0.10 | +0.14, TimedOut | 10.4 / 13.6 / 19.2 |
| 3 | −0.34 | **−0.64** | −0.58 | 16.3 / 18.8 / 11.3 |
| 4 | −0.33 | **−0.43** | −3.05 (skips the loops) | 5.6 / 6.5 / 4.7 |

The figures are seconds against the P-return. The plans are as good as at N ≤ 40, and the solves
are 2–4× faster on the desktop.

### 2.3 Capped at 12 samples, 300 ms latency

The plan starts 0.3 s after it is posed, from the state predicted 0.3 s ahead. That is about what the
SystemCore takes (§3).

| Scenario | REJOIN_FROZEN | REJOIN_AHEAD | REPLAN_TO_END |
| --- | --- | --- | --- |
| 1 | +0.00 | **+0.00** | −0.40, TimedOut |
| 1b | +0.22 | −0.31 | −0.28, TimedOut |
| 1c | +0.42, TimedOut | +0.16, TimedOut | +0.22, TimedOut, 14 recovery keep-out loops |
| 3 | −0.25 | **−0.47** | −0.29 |
| 4 | +0.00 | **+0.00** | +0.00 |

In scenarios 1 and 4 the rejoin plans were posed and used, but they were abandoned. 0.3 s of P-return
puts the robot more than 0.5 m from where the rollout predicted, so the run ends exactly as the
P-return's does. Only the off-start case, where the robot is at rest and the prediction is
trivial, keeps its gain.

---

## 3. Solve time on the SystemCore [measured]

These are scenario 1, 1b and 1c's posed problems (`scenario1-requests.txt`), re-solved by
`ReplaySolves`. Each was solved 15 times after 5 untimed passes, with a 1 s timeout. The status is
the replay's own: the replay timeout is 1 s, where the sim's was 100 ms, so some problems that
timed out in the sim succeed here and the reverse.

| Problems | Constraints | Median solve range (ms) | Worst (ms) | Statuses |
| --- | --- | --- | --- | --- |
| N = 16–38 (as the sim posed them) | keep-out + walls | 220 – 850 when successful | 904 | 4 of 14 `SUCCESS`; the rest `TIMEOUT` at 1 s |
| N = 12 | keep-out + walls | 103 – 349 when successful | 519 | 12 of 14 `SUCCESS`; 1 `TIMEOUT`, 1 `FACTORIZATION_FAILED` |
| N = 12 | none (same problems, obstacles removed) | 25 – 75 when successful | 83 | 11 of 14 `SUCCESS`; 3 `LOCALLY_INFEASIBLE` at 640–870 ms |
| N = 16–38 | none | 43 – 294 when successful | 467 | 11 of 14 `SUCCESS` |

Per problem, N = 12 with keep-out and walls:

| Scenario | Strategy | Iterations | Median / worst (ms) | Desktop median (ms) |
| --- | --- | --- | --- | --- |
| 1 | REJOIN_FROZEN | 18 | 103 / 186 | 7.8 |
| 1 | REJOIN_AHEAD | 32 | 167 / 301 | 12.7 |
| 1 | REPLAN_TO_END | 47 / 37 | 230 / 250, 186 / 192 | 17.9 |
| 1b | REJOIN_FROZEN | 174 / 37 | `TIMEOUT` / 197 | — / 14.4 |
| 1b | REJOIN_AHEAD | 141 / 44 | `FACTORIZATION_FAILED` 660 / 236 | — / 17.4 |
| 1b | REPLAN_TO_END | 67, 59, 49 | 349, 304, 257 | 22.8 |
| 1c | REJOIN_FROZEN | 26 | 156 / 298 | 10.4 |
| 1c | REJOIN_AHEAD | 35 | 193 / 205 | 13.6 |
| 1c | REPLAN_TO_END | 51 | 271 / 498 | 19.2 |

What this means:

- The SystemCore is **12–15× slower than the desktop** on these problems at N = 12, and 19–22× at the larger N (220.8 against 11.3 ms, 596 against 27.7 ms). The note's bench measured
  10–13× on smaller ones.
- The keep-out costs most of it. The same problems without obstacles solve in 25–75 ms, which
  matches the note's bench (20–70 ms). But without the circle, replan-to-end plans straight through
  it (plan 1.19 s against 1.50 s), so the constraint cannot simply be dropped.
- The first solve in a cold JVM took 130–259 ms of solve and 115–137 ms of setup (expression
  building and JNI loading).
- **A bad problem fails slowly.** The infeasible and timed-out problems took 640–1000+ ms to say
  so. That is the note's finding again, so the robot-side timeout is not optional.

---

## 4. Limits of this prototype [inferred]

- **The plant is the 3D Jolt sim with PathFollowingTest's low centre of mass.** No chassis has
  driven any of it. The shoves are forces at the centre of mass, with no torque.
- **#217 is not merged.** Every return's finish time includes the re-pause stutter after resume,
  which costs more than the return itself (P-return, scenario 1: 4.24 s against a clean 1.95 s).
  A ramp would shorten every row, and probably more for the returns than for the plans, which
  resume at speed.
- **The latency model is a fixed delay.** A real background solve takes a variable time. The
  prediction is a point-mass rollout of the P-return, which is good enough at 0.1 s and not at
  0.3 s (§2.3).
- **One plan per pause, three per path.** There is no replanning while a plan runs. An
  abandoned plan falls back to the P-return for the rest of the pause.
- **Keep-out loops at 1 mm depth** (rejoin-frozen, 1b and 1c) come from the constraint holding
  only at samples and interval midpoints. The 3 cm margin nearly covers that gap. A stricter
  margin would cost more solve time.
- **The trigger** (0.5 m or 15°) was not tuned. Scenario 2 never reaches it on distance.

---

## 5. Machines and conditions [measured]

- **Desktop:** Apple M5 Pro (18 cores), macOS, Temurin 25.0.3, through `./gradlew test`. Solve
  times are with the JIT warmed by 5 solves, then each successful problem re-solved 15 times.
- **SystemCore:** the bench box in `on-robot-replanning.md`'s versions table (`192.168.1.202`,
  Raspberry Pi 5, 4 cores, PREEMPT_RT, OpenJDK 25.0.2). **`robot.service` was running**, with a load
  average of about 2.1. The run was standalone in a `mktemp -d` directory under `/tmp`, with no
  deploy. It used the jars and `linuxsystemcore` natives that `build.gradle` pins
  (`2027.0.0-alpha-8-210-gafecc1194`).
- **WPILib:** the same pin. Sleipnir `v0.6.6`.

---

## 6. Reproducing

On the branch `prototype-219`:

```sh
./gradlew test --tests first.robot.prototype.RejoinPlannerTest
./gradlew test --tests first.robot.mechanisms.KnockScenariosTest -i   # prints the §2.1 table
MAX_SAMPLES=12 ./gradlew test --tests first.robot.mechanisms.KnockScenariosTest -i   # §2.2
LATENCY=0.3 MAX_SAMPLES=12 ./gradlew test --tests first.robot.mechanisms.KnockScenariosTest -i   # §2.3
```

Each run writes `build/prototype-219/results.md` and `scenario1-requests.txt`. For the SystemCore,
compile `RejoinPlanner`, `KeepOut` and `ReplaySolves` with `javac --release 25` against the jars
`rejoin-bench/run.sh` lists, then copy them over with the `linuxsystemcore` natives. Run:

```sh
java --enable-native-access=ALL-UNNAMED -cp "classes:<jars>" -Djava.library.path=nat \
  first.robot.prototype.ReplaySolves scenario1-requests.txt 15 1.0 [no-obstacles]
```

`TRACE="1.:REJOIN_AHEAD"` prints the pose every 50 ms for one scenario and strategy.
