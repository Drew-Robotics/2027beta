# Our own vendor-free swerve plant

Simulation is our own vendor-free plant in `first.robot.sim` (no `com.revrobotics` or `com.ctre` imports): a `DCMotorSim` per axis driven by a plain model of the SPARK's onboard loop at 1 ms under the 5 ms setpoint, written back into REV's sensor sims. WPILib ships no swerve sim, REV's `SparkSim` could not load or close our steer loop, and this keeps the physics testable in plain JUnit (`docs/research/physics-sim.md`).

## Considered Options

- maple-sim: no 2027 release, and it expects an AdvantageKit IO layer.
- REV's `SparkSim.iterate`: failed to load and closed on the wrong sensor at alpha-6. Re-test on alpha-7 (see `SparkOutputSim`).
- dyn4j contact physics: cost measured on the bench Pi, not adopted.

## Consequences

The sim has no slip, drag or collisions, so the chassis reaches `MAX_VELOCITY` exactly and nothing in it can stand in for a traction limit.
