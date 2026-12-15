# Vision enters through one pose seam, and is simulated against the sim world

The season's vision code lives in `first.robot.vision`, a field on `Robot` that reads PhotonVision `PhotonCamera`s and calls `PoseEstimator.visionUpdate(pose, monotonic seconds, stdDevs)`, `PoseEstimator.lastResetTimestamp()` and `Drive.maxAbsYawRate(start, end)`, its only ways into the estimate. That package is the part rewritten each season; everything else here stays. In simulation it holds one `PhotonCameraSim` per camera and runs PhotonLib's frame loop itself: each frame takes the camera pose from the 3D **true pose** and the camera's robot-to-camera transform, asks for the **visible tags**, and gives PhotonLib only those, because PhotonLib's own sim sees tags through the field. It reaches the sim only through `Drive.truePose()` and `Drive.sightTags(...)`, which answer empty on a robot, so the vision package never holds the plant. The visibility query is vendor-free, so the sim package rules still hold. Standard deviations are mandatory because WPILib's three-argument overload is sticky, and the 1.5 s yaw-rate history fails closed and survives `resetPose`. A frame captured before the last `resetPose` is rejected as `CapturedBeforeReset`: it saw the robot where the reset says it is not, and the estimator would otherwise apply it at the reset.

## Considered Options

- No vision types in the repo, only the pose seam: we did this, and dropped it, because every gate teams use and every PhotonLib estimator strategy needs camera data the seam can't carry (`docs/research/vision-filtering.md`), so nothing could be compared in simulation.
- `VisionSystemSim.update`: it gives every camera every tag and publishes through `SmartDashboard`.
- Our own camera model: PhotonLib's sim already models FOV, latency, noise and distortion, and runs the same results path as the robot.
- The `PoseEstimator` javadoc's ~1 m disagreement gate: one bad reset locks vision out for good, and no surveyed team builds it.
- A vision-seeded pose reset.

## Consequences

A measurement must arrive in WPILib's field frame (origin at field centre, +X toward the blue alliance wall), the frame WPILib's AprilTag layouts use. The simulated tags come from the welded 2026 layout, matching the field the **collision model** was made from.

A tag is hidden if any of its four corners is blocked. Rays ignore our own chassis, so a bumper or mechanism in a camera's view is not modelled.

Every camera property is a placeholder for an OV9281-class camera until the real cameras are calibrated.

Vision simulation runs in desktop simulation and in tests, not on the bench Pi.

After the clock and yaw-rate checks, a measurement is held to `PoseLimits`, which read only the measurement, the tags its solve used and the field's size, never the estimate: `OutsideField` past half a metre beyond a wall, `OffTheFloor` outside -0.5 m to 1.0 m (6328's 2026 values), and `TagsTooFar` when the solved camera is more than 7 m from those tags on average. That is past 5687's 6 m, because the std devs already scale with the square of distance and both simulated runs that stop far from tags sit at 6.4 m to 6.6 m, which 6 m would have rejected. Ambiguity, tag area and implied speed are left out: the first two only matter to single-tag solves, and the third compares against the estimate.

A frame with no multi-tag solve but a target is a single-tag frame, unless `VisionConfig.singleTagFrames` is off: PhotonLib's `estimatePnpDistanceTrigSolvePose` takes the best target's range and pixel bearing and turns them into the field with our own heading at capture, `PoseEstimator.headingAt`, so the PnP rotation and any ambiguity flip in it are never read. It returns that heading on the floor, so the frame carries no vision heading: it takes the std-dev model's single-tag branch, infinite in height and rotation, and is rejected as `NoHeadingHistory` when the estimator has no odometry since a reset. Each verdict logs its `Strategy`. 6324's constrained SolvePnP is native and photontargeting builds no linuxarm64; 6328's lowest-ambiguity pick still trusts a PnP rotation.

PhotonLib publishes only to NetworkTables, so the vision code logs each camera's result through telemetry itself (ADR 0005).

Teleop's **driver heading** is the gyro plus an offset `PoseEstimator` keeps beside the estimate, never the estimate itself, so a vision update cannot turn the driver's forward; `resetPose` sets that offset as well as the pose.

WPILib's `PoseEstimator3d` deletes every vision update newer than one it is handed, and upstream tests treat that as intended. Cameras are drained one after another and their latencies differ, so frames do arrive out of capture order. `PoseEstimator` keeps the measurements it accepted within the estimator's 1.5 s buffer and, after a late one, re-applies the newer ones in capture order, which lands where in-order arrival would have. `Drive/Vision/Replays` counts how often that happens; the replayed measurements are not logged again.

While the robot is disabled, `Vision` multiplies every std dev it hands the seam by `VisionConstants.DISABLED_STD_DEV_FACTOR` (0.3), so a robot set down somewhere other than its seed pulls onto where the cameras see it, and logs the scaled vector as the camera's `StdDevs`. It is a Kalman blend, not a reset, and it scales the vision side because `PoseEstimator3d` fixes the state std devs at construction; the gain depends only on their ratio, so this is 254's disabled-odometry switch from the other side. It covers heading too: the driver heading does not read the estimate, so nothing a driver feels moves. With the placeholder model the gain is already high, so in simulation it only shortens convergence from 0.12 s to 0.065 s five metres from the hub, and it costs a little steady-state jitter while disabled; it is kept because the measured camera std devs are not yet known. An autonomous start's `resetPose` still overwrites whatever it converged to.
