# Contact physics behind the simulation seam

Collisions became a stated requirement, and the field is not flat: the 2026 bump tilts a robot and the trench stops only a tall one. So behind the unchanged seam the chassis is one 3D Jolt rigid body (jolt-jni) in a package-private **sim world**, with height, pitch and roll. Each wheel is a ray cast down to the ground and pushes the chassis through a friction circle on the load the solver gives that wheel. Both motors are torque sources on stored wheel state. The field is the **collision model**: a JSON file of boxes, cylinders and convex hulls in the WPILib field frame, with a floor slab, made from FIRST's **field model** by `tools/field-collision` and loaded as static bodies. The package may import only `java.*`, `org.wpilib.*`, `com.github.stephengold.joltjni.*` and `first.robot.*`. No engine type appears in a public member, and no class extends or implements one, because the opmode scanner loads every class under `first.robot` and a missing supertype takes the robot program down (`docs/research/dyn4j-classpath.md`). `SimPackageRuleTest` enforces all three.

## Considered Options

- The free-space plant, a `DCMotorSim` per axis: nothing stopped the chassis sliding across its wheels or driving through a wall, and a `DCMotorSim` cannot take a load.
- A 2D dyn4j body, which we ran and dropped: it has no height, pitch or roll, so the bump and the trench cannot exist in it, and every wheel carries a static quarter of the weight.
- maple-sim: no 2027 release, and it expects an AdvantageKit IO layer.
- Other 3D engines: MuJoCo's Java binding and physx-jni have no Linux ARM64 build for the Pi, and the Rapier binding is dead. ode4j is pure Java and was kept as a fallback, but jolt-jni worked. Libbulletjme was not tried.
- Collision shapes drawn by hand: a season's field has hundreds of parts. The tool keeps or drops each part by rule, with every decision shown and open to a hand mark in its GUI.
- A cap on the number of collision shapes: static bodies are not simulated, only searched, so the whole 2026 field (1,144 shapes) costs about 40 µs more per loop on the Pi than three hand-built shapes. The limit is the loop time instead.
- A cutoff that drops parts above the robot's height: it dropped the hub top, the outpost chute doors and the driver station panels, all wanted, so it is off by default.
- Body damping for drag: it resists a sideways shove the same as rolling, so each drive axis has a constant **rolling resistance** instead.
- Scaling a slipping wheel's along and across forces back in proportion: a wheel sliding sideways then spins free of the ground, so a sliding tyre's force opposes its slip velocity.
- Limiting braking current at the drive limit: the limit cuts the duty cycle toward zero and cannot push it past zero, so a braking current is not limited. Unverified against a SPARK.

## Consequences

The plant must stay within 0.5 ms of each 5 ms loop on the bench Pi. With the whole 2026 field loaded it takes p50 105 µs and p99 268 µs. Loading the field takes about 0.4 s, or 1.7 s on a cold JVM, once at startup.

Jolt is native. Its library ships in the deployed jar for every platform but loads only when the 3D plant is built, which happens only in simulation, so the real robot never loads it. It needs glibc 2.38 on the Pi.

The Pigeon2 sim gets pitch and roll as well as yaw. Nose-up is negative pitch, which is WPILib's sign; the Pigeon's own sign is unchecked.

A wheel is a single ray from its axle, so it feels a ramp only once the axle is over it. That gives load spikes at each ramp's start (about 530 N, and up to 2.5 kN on landing). Casting the wheel's shape instead of a ray would remove them.

The collision model is not yet within 2 cm of the field model everywhere: 456 of 652 kept parts are, because the 2 cm check also counts holes and channels a robot cannot reach.

Every physical number is a placeholder: the robot's height, centre-of-mass height and pitch and roll inertias are marked unverified, wheel friction is one ramp-test figure used for sliding and sideways too, and the other inertias, rolling resistance, steer friction and wall contact are unmeasured.

An autonomous places the simulated robot at its path's start, because with walls a path driven from wherever the chassis was left runs into one.

The 3D plant and the tool are proven on the prototype branches `prototype/sim-3d` and `prototype/field-collision` (#191, #192). Until they are ported, main still runs the 2D dyn4j plant this replaces.
