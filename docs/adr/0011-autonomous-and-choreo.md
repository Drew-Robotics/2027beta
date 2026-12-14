# Choreo files, our own loader and follower

WPILib 2027 has no holonomic follower and ChoreoLib has no Commands v3 build, so paths are drawn in the Choreo GUI, committed as `.traj`, and reshaped by one class (`TrajectoryLoader`) into WPILib `HolonomicTrajectory`s in WPILib's field frame (origin at field centre, +X toward the blue alliance wall), read eagerly in `Robot`'s constructor and followed by our own follower. Which Choreo generates them, and what the follower feeds forward, is ADR 0019. This keeps ChoreoLib's v2 scheduler off the classpath, puts the whole Choreo surface in one file, and moves a 63 ms cold parse off the enable transition (`docs/research/choreo.md`).

## Considered Options

- ChoreoLib: no 2027 or Commands v3 build, and a v2 scheduler beside v3 has no mutual exclusion.
- PathPlanner: no Commands v3 or 2027 roadmap.
- A build-time Gradle converter: puts a generated file beside its source.

## Consequences

An auto's `resetPose` with the path's start is also teleop's **driver heading**, so an auto that starts with the robot's front to its driver leaves teleop driving the right way.
