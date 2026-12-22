# Our vision path against PhotonVision's GTSAM localizer, in simulation

**Research for:** [Drew-Robotics/2027beta#203](https://github.com/Drew-Robotics/2027beta/issues/203)
**Date:** 2026-12-22

Is the factor graph enough better than the coprocessor solve plus `PoseEstimator` (ADR 0012) to be
worth an ADR replacing it, and does it degrade worse when the camera model is wrong?

## Answer

**Not on this evidence. Measure a real camera's corner noise first.**

- **Typical error is a tie.** With no added fault the medians are 0.4 cm each.
- **The graph's gain is in the tail, and it grows with corner noise.** At 2 px the lap's p95 is
  10.3 cm against 19.8 cm, and its worst is 22 cm against 77 cm.
- **A wrong focal length hurts both alike. A wrong mount or timestamp hurts the graph more.** With
  the mount off by 15 mm and 3° its median is 3.4 cm against 1.6 cm; with 15 ms of jitter its worst
  is 101 cm against 21 cm.
- **Neither survives bad detections.** With 2 % of tags 40 px off, the worst error is 1.4 m for the
  graph and 4.5 m for ours. The localizer has no robust loss or gate, and
  our `PoseLimits` catch only poses that are impossible or too far from their tags.
- **The simulation is only partly believable** (next section), so the size of these gaps is not
  established. All of it is `[executed]` in simulation; none is measured on a robot.

If the real cameras' corner noise is near our simulated 0.25 px there is nothing to gain. If it is
1 px or more, the graph is worth a robot trial, after its mounts are calibrated.

## Does the simulation reproduce 2026?

Partly: the median yes, given more noise than we simulate; the tail no.

One camera on Robot2026's `UpperPortCamera` mount, aiming at the red hub from 2.9 m to 5.5 m with
the heading swinging 15° each way, solved the way that robot's `Camera.java` did at `6e130c4`:
multi-tag when only hub tags were in it, otherwise the least ambiguous tag's own PnP. The error is
against the fused pose when the frame arrived, which is what its log held.

| | median | p90 | max |
|---|---|---|---|
| Robot2026, three matches ([§6](robot2026-match-logs.md)) | 0.21-0.62 m | 1.1-2.9 m | 7.2-15.6 m |
| our simulated camera | 0.04 m | 0.14 m | 3.3 m |
| + corner noise 1 px | 0.18 m | 4.5 m | 11.6 m |
| + corner noise 2 px | 0.51 m | 8.4 m | 11.9 m |
| + every mild fault below | 0.20 m | 5.4 m | 11.8 m |

`VisionSim`'s camera is five to fifteen times too good by the median. The noise that fixes the median
makes the p90 two to seven times too large, so independent Gaussian noise on each corner is not the
real error. The camera differs too: Robot2026 simulated its own as 1600x1304 over 55°, ours is
1280x800 over 70°. Its fused pose also carried its own drift, which this does not model.

Our path never reads that single-tag rotation (ADR 0012), so its fused error in the 2 px case has a
median of 1.0 cm and a p95 of 5.9 cm. The graph's are 1.0 cm and 3.2 cm.

## Results

Five seeds each, translation error on the floor against the true pose, median / p95 / max in cm.
Every table, with heading, recovery and the hub, is in
[`gtsam-comparison-tables.md`](gtsam-comparison-tables.md).

| fault | current | GTSAM |
|---|---|---|
| none | 0.4 / 1.8 / 12.8 | 0.4 / 1.3 / 3.1 |
| focal length +1 % | 3.0 / 6.1 / 13.1 | 3.1 / 5.3 / 6.5 |
| focal length +3 %, centre 8 px | 8.7 / 17.0 / 23.0 | 8.9 / 15.6 / 18.5 |
| mount 5 mm, 1° | 0.7 / 3.3 / 13.3 | 1.3 / 3.2 / 7.9 |
| mount 15 mm, 3° | 1.6 / 7.0 / 18.1 | 3.4 / 8.4 / 20.8 |
| corner noise 1 px | 1.9 / 9.4 / 59.0 | 1.0 / 5.2 / 11.1 |
| corner noise 2 px | 3.8 / 19.8 / 77.3 | 1.7 / 10.3 / 22.1 |
| 2 % of tags off by 40 px | 0.6 / 9.2 / 452.4 | 0.5 / 6.0 / 143.1 |
| 10 % of tags off by 40 px | 2.1 / 52.1 / 1052.8 | 1.4 / 31.9 / 125.2 |
| timestamp jitter 5 ms | 1.1 / 3.9 / 12.6 | 1.3 / 4.7 / 14.6 |
| timestamp jitter 15 ms | 2.7 / 9.6 / 21.2 | 3.4 / 12.0 / 101.2 |
| wheels worn 2 % | 0.5 / 2.0 / 12.4 | 0.5 / 1.6 / 3.8 |
| all the mild ones | 4.8 / 15.4 / 449.6 | 4.6 / 10.6 / 145.1 |

Heading ties at the median. A mount that is 1° or 3° out puts both headings 1.2° or 3.5° out.

### After a hit

The shoves are 1350 N for 0.2 s. No fault added; median of five seeds.

| hit | peak, current | peak, GTSAM | back under 5 cm, current | GTSAM |
|---|---|---|---|---|
| shove, square | 20 cm | 14 cm | 0.00 s | 0.00 s |
| shove, off centre | 69 cm | 52 cm | 0.84 s | 0.80 s |
| four 4 m/s reversals | 15 cm | 15 cm | 0.00 s | 0.00 s |

Zero means it was already under 5 cm when the hit ended.

### Tuning matters as much as the method

- `PhotonLocalizer`'s default odometry noise, 0.1 m and 0.1 rad a step, is unusable: with bad
  detections it threw on hundreds of optimizes and ended metres to kilometres away.
- Three times our shipped std devs lowers the lap's p95 from 1.8 cm to 1.1 cm, but raises it from
  11.6 cm to 17.9 cm in the run with hits. The shipped value is the safer one.

## Method

`EstimatorComparison` drives the real `Drive` and its plant (ADR 0016) by the true pose, so no
estimate changes the motion. `VisionSim` makes one stream of frames per camera. `FrameFaults` spoils
each frame and redoes the coprocessor's solves with the calibration the estimators believe. The
result goes to `Vision` over NetworkTables and to the graph as corners. Every condition rides along
in the same drive, so all share its motion and base noise.

- Both get the same odometry, with slipping wheels left out (ADR 0020). The graph's estimate is
  logged and never fused.
- The graph gets every frame. Ours applies its own gates.
- The graph optimizes every 20 ms on the robot thread here, so its solve time is not counted. The
  bench measured 3 ms at p99.
- **Lap:** 15 s round a 1.8 m circle at 2 m/s, turning 90°/s, both cameras. **With hits:** 20 s of
  the same.

**Base camera noise:** 1280x800, 70° diagonal, 50 fps, 30 ± 10 ms latency, 0.25 ± 0.08 px a corner,
no distortion. The faults add to it. Mount errors are the same offset on all three axes, in the
camera's frame. Corner noise and jitter are Gaussian. An outlier shifts a whole tag by a Gaussian of
40 px.

**Tuning:** seeds 101-103, never reused for results. The graph's best by the geometric mean of three
p95s is 5 mm and 1 mrad an odometry step with 0.5 px corners. The corner figure was not swept, and
neither path was told when noise went up.

## Limits

- The gyro is perfect, which flatters both headings.
- Distortion is not simulated, and the localizer's `Cal3S2` cannot model it.
- The localizer gives both halves of an odometry step it splits for a frame the whole step's noise,
  so it trusts odometry less than it is told to.
- `VisionSim` stamps each true pose 5 ms early, because the plant moves on before the clock does.
  At 2 m/s that is 1 cm. The comparison steps the clock first; the robot's simulation still has it.
- With bad detections, the library-noise column does not repeat exactly between runs. The others
  repeat to the last digit or so.

## Reproduce

`./gradlew gtsamSweep` takes about three minutes and writes `logs/gtsam-sweep.md`.
`GtsamComparisonTest` runs one seed in `./gradlew test`.
