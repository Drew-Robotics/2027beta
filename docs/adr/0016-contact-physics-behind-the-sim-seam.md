# Contact physics behind the simulation seam

Collisions became a stated requirement, which the free-space plant could not reach, so behind the unchanged seam the chassis is now one dyn4j rigid body in a package-private **sim world**: each wheel pushes it through a friction circle, both motors are torque sources on stored wheel state, and the field boundary is four static bodies that `Drive` opts into. The package may import only `java.*`, `org.wpilib.*`, `org.dyn4j.*` and `first.robot.*`, no dyn4j type appears in a public member, and no class extends or implements one, because the opmode scanner loads every class under `first.robot` and a missing supertype takes the robot program down (`docs/research/dyn4j-classpath.md`); `SimPackageRuleTest` enforces all three.

## Considered Options

- The free-space plant, a `DCMotorSim` per axis: nothing stopped the chassis sliding across its wheels or driving through a wall, and a `DCMotorSim` cannot take a load.
- maple-sim: no 2027 release, and it expects an AdvantageKit IO layer.
- dyn4j body damping for drag: it resists a sideways shove the same as rolling, so it is set to zero and each drive axis has a constant **rolling resistance** instead.
- Scaling a slipping wheel's along and across forces back in proportion: a wheel sliding sideways then spins free of the ground, so a sliding tyre's force opposes its slip velocity.
- Limiting braking current at the drive limit: the limit cuts the duty cycle toward zero and cannot push it past zero, so a braking current is not limited. Unverified against a SPARK.

## Consequences

One engine step per `update()`, through `world.step(1, dt)` only; dyn4j's `update` accumulates against 1/60 s and would step once every 17 calls. At-rest detection is on, so a creep under 1 cm/s for half a second reads as exactly zero, and the chassis must apply no zero force because any applied force wakes the body.

Load on each wheel is a static quarter of the weight. Weight transfer, speed-proportional loss and air drag are left out by name, so a straight launch never slips and a hard direction change at speed does.

Every physical number is a placeholder: wheel friction is one ramp-test figure used for sliding and sideways too, and the inertias, rolling resistance, steer friction, wall contact and field size are unmeasured.

An autonomous places the simulated robot at its path's start, because with walls a path driven from wherever the chassis was left runs into one.
