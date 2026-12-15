# Choreo files, our own loader and follower

WPILib 2027 has no holonomic follower and ChoreoLib has no Commands v3 build, so paths are drawn in the Choreo GUI, committed as `.traj`, and reshaped by one class (`TrajectoryLoader`) into WPILib `HolonomicTrajectory`s in WPILib's field frame (origin at field centre, +X toward the blue alliance wall), read eagerly in `Robot`'s constructor and followed by our own follower. Which Choreo generates them, and what the follower feeds forward, is ADR 0019. This keeps ChoreoLib's v2 scheduler off the classpath, puts the whole Choreo surface in one file, and moves a 63 ms cold parse off the enable transition (`docs/research/choreo.md`).

## Considered Options

- ChoreoLib: no 2027 or Commands v3 build, and a v2 scheduler beside v3 has no mutual exclusion.
- PathPlanner: no Commands v3 or 2027 roadmap.
- A build-time Gradle converter: puts a generated file beside its source.

## Consequences

An auto's `resetPose` with the path's start is also teleop's **driver heading**, so an auto that starts with the robot's front to its driver leaves teleop driving the right way.

The follower samples by **path clock**, not wall clock, and stops that clock when the robot is knocked off the path: once the translation error to the sample has stayed above 0.25 m for 0.1 s it holds the sample and drives back on P alone, with no velocity feedforward, acceleration or **wheel force** (they describe a manoeuvre the robot is not making), and restarts the clock under 0.10 m. A wall clock runs the setpoint round a bend while a defender holds the robot, and P then pulls it straight across the inside of the corner. Translation error rather than cross-track, because a robot pinned head-on shows only as lag. A path ends as timed out past its duration plus a margin in path time, or after 3 s paused in all; the cap never restarts the clock, which is what brings the corner cut back (2053's `ResilientFollowPathCommand` force-resumes). The feedforward steps back in at full on resume with no ramp: the robot lags and pauses again a few times while it regains the plan's speed, which costs time but stays on the path. In sim a second's hold costs about 1.8 s of pause that way; the 3 s cap leaves room for it and still lets a 20 s auto give up on one pinned path and run the next. 0.25 m sits well above the 0.1 m the hardest simulated path peaks at, so a clean run never pauses.
