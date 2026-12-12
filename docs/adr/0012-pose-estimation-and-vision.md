# Vision enters through one pose seam

Vision enters only through `PoseEstimator.visionUpdate(pose, monotonic seconds, stdDevs)` and `Drive.maxAbsYawRate(start, end)`, and the repo holds no vision types, filtering or vision-seeded reset, because every gate teams use needs camera data a pose seam can't carry and the vision class is the part replaced each season (`docs/research/vision-filtering.md`). Standard deviations are mandatory because WPILib's three-argument overload is sticky, and the 1.5 s yaw-rate history fails closed and survives `resetPose`.

## Considered Options

- The `PoseEstimator` javadoc's ~1 m disagreement gate: one bad reset locks vision out for good, and no surveyed team builds it.
- A `VisionSource` interface.
- A vision-seeded pose reset.

## Consequences

A measurement must arrive in WPILib's field frame (origin at field centre, +X toward the blue alliance wall), the frame WPILib's AprilTag layouts use.

Teleop's **driver heading** is the gyro plus an offset `PoseEstimator` keeps beside the estimate, never the estimate itself, so a vision update cannot turn the driver's forward; `resetPose` sets that offset as well as the pose.
