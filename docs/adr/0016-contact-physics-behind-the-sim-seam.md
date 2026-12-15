# Contact physics behind the simulation seam

Collisions became a stated requirement, and the field is not flat: the 2026 bump tilts a robot and the trench stops only a tall one. So behind the unchanged seam the chassis is one 3D Jolt rigid body (jolt-jni) in a package-private **sim world**, with height, pitch and roll. Each wheel is its own cylinder, cast down along the chassis's up to the ground; the cast gives the wheel's load, from a spring and damper, and the ground's plane under that wheel. The four tyres push the chassis together, solved as one small contact problem in each wheel's ground plane, so the mass each wheel accelerates is the chassis's and not a quarter of it, and a wheel's grip is a friction circle on its own load. The chassis is two shapes: the frame, from the belly pan's clearance to the robot's height, and a bumper ring at the game's bumper height, so on a bump the bumper can meet the ramp before a wheel does. Both motors are torque sources on stored wheel state. The field is the **collision model**: a JSON file of boxes, cylinders and convex hulls in the WPILib field frame, with a floor slab, made from FIRST's **field model** by `tools/field-collision` and loaded as static bodies. The package may import only `java.*`, `org.wpilib.*`, `com.github.stephengold.joltjni.*` and `first.robot.*`. No engine type appears in a public member, and no class extends or implements one, because the opmode scanner loads every class under `first.robot` and a missing supertype takes the robot program down (`docs/research/dyn4j-classpath.md`). `SimPackageRuleTest` enforces all three.

## Considered Options

- The free-space plant, a `DCMotorSim` per axis: nothing stopped the chassis sliding across its wheels or driving through a wall, and a `DCMotorSim` cannot take a load.
- A 2D dyn4j body, which we ran and dropped: it has no height, pitch or roll, so the bump and the trench cannot exist in it, and every wheel carries a static quarter of the weight.
- maple-sim: no 2027 release, and it expects an AdvantageKit IO layer.
- Other 3D engines: MuJoCo's Java binding and physx-jni have no Linux ARM64 build for the Pi, and the Rapier binding is dead. ode4j is pure Java and was kept as a fallback, but jolt-jni worked. Libbulletjme was not tried.
- Collision shapes drawn by hand: a season's field has hundreds of parts. The tool keeps or drops each part by rule, with every decision shown and open to a hand mark in its GUI.
- A cap on the number of collision shapes: static bodies are not simulated, only searched, so the whole 2026 field costs about 40 µs more per loop on the Pi than three hand-built shapes. The limit is the loop time instead.
- A cutoff that drops parts above the robot's height: it dropped the hub top, the outpost chute doors and the driver station panels, all wanted, so it is off by default.
- Body damping for drag: it resists a sideways shove the same as rolling, so each drive axis has a constant **rolling resistance** instead.
- A ray per wheel: it feels a ramp only once the axle is over it, so the load spikes at every ramp's start.
- Each wheel solved alone on a quarter of the mass: opposite wheels then fight, and only the grip limit sees the real load.
- Scaling a slipping wheel's along and across forces back in proportion: a wheel sliding sideways then spins free of the ground, so a sliding tyre's force opposes its slip velocity.
- Limiting braking current at the drive limit: the limit cuts the duty cycle toward zero and cannot push it past zero, so a braking current is not limited. Unverified against a SPARK.

## Consequences

The plant must stay within 0.5 ms of each 5 ms loop on the bench Pi. With the whole 2026 field loaded, a loop of five sub-steps takes p50 about 136 µs on the bench Pi, and p99 between 456 and 556 µs (`./gradlew simCost`; 40 µs and 67 µs on an M-series Mac). The Pi was measured in a second JVM beside the bench's running robot program, at a load average over 3 on four cores, so the tail is pessimistic and unconfirmed inside a real sim-hitl run. On a bare floor the same plant takes p50 119 µs: the field costs about 20 µs of it, and the rest is the plant's own JNI calls and solve. The plant allocates nothing per sub-step beyond the module states it returns, so the collector stays out of the tail. Loading the field takes about 1.2 s on the Pi, once at startup.

Jolt is native. Its library ships in the deployed jar for every platform but loads only when the 3D plant is built, which happens only in simulation, so the real robot never loads it. It needs glibc 2.38 on the Pi.

The Pigeon2 sim gets pitch and roll as well as yaw. Nose-up is negative pitch, which is WPILib's sign; the Pigeon's own sign is unchecked.

A cast wheel feels a ramp as soon as its tread touches it. What spike is left at a ramp's start is the placeholder damping meeting the ramp's closing speed, not geometry: about 1.1 times the static load plus damping times speed times the ramp's sine.

The engine is single precision, so a pose is good to about 10 µm, not exactly what was set.

With a centre of mass 0.20 m up, a hard launch or stop at the current limit moves enough load off one axle to slip its wheels, as `docs/research/wheel-cof.md` predicted. Tests that measure path tracking or odometry rather than slip use 0.10 m.

The chassis log carries the true 3D pose, each wheel's load, and whether the chassis itself touches the field (`ChassisContact`), so a bumper on a ramp can be told from a wheel on one.

The collision model is committed, so nobody runs the tool to build or simulate. It is not yet within 2 cm of the field model everywhere: 456 of 652 kept parts are, because the 2 cm check also counts holes and channels a robot cannot reach.

The frame and bumper follow the 2026 rules: frame perimeter at bumper height without bumpers, a bumper ring of 2.5 in noodle, 0.75 in plywood and a 1/16 in gap, its bottom at 1.625 in so a 5 in bumper sits centred in R405's 2.5–5.75 in zone, and the belly pan 1.25 in up. Every other physical number is a placeholder: the frame's 27 in sides, the robot's height, the wheel's width, the centre-of-mass height and the pitch and roll inertias are marked unverified, as are the tyre's spring, damper and give; wheel friction is one ramp-test figure used for sliding and sideways too, and the other inertias, rolling resistance, steer friction and wall contact are unmeasured.

An autonomous places the simulated robot at its path's start, because with walls a path driven from wherever the chassis was left runs into one.
