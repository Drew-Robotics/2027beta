# 2027beta drive base

Team 8852's 2027 SystemCore swerve drive base: the robot code every season's mechanisms are built on, and the bench and CI that check it. These are the words this project invents or uses in a sense of its own.

## Language

### Upstream and the template

**Upstream**:
allwpilib and the vendor libraries, as opposed to this repo.
_Avoid_: the library, the framework

**The flagship**:
`rebuiltcmdv3`, the only complete Commands v3 swerve robot **upstream** ships, and the model for most of this repo's command style.
_Avoid_: the example, the reference robot

**The stock template**:
The project the 2027 GradleRIO generator produces, which this repo started from.
_Avoid_: the skeleton, the base project

**Departure**:
A named, justified edit to **the stock template**, carrying a one-line comment at the edit.
_Avoid_: customisation, tweak

**The year gate**:
GradleRIO's check that every vendordep declares exactly the `wpilibVersion` it expects (`wpilibYear` before beta 1), which can differ from what **upstream**'s own files declare.
_Avoid_: version check

**A carry**:
A copy of **upstream** code kept in this tree, edited only to track upstream or finish porting it, and deleted once upstream ships its own.
_Avoid_: fork, vendored copy

### Writing robot code

**Mechanism**:
A class that a **Command** needs exclusive ownership of, such as `Drive`; a class only read, or owned by another mechanism, is not one.
_Avoid_: subsystem

**Opmode**:
One selectable robot behaviour, picked on the Driver Station, built when selected and closed when deselected or disabled.
_Avoid_: mode, routine, op mode

**`@Utility` opmode**:
An **Opmode** for **bring-up**, checks or calibration rather than a match, which never runs unattended.
_Avoid_: test mode, debug opmode

**Bring-up**:
The first bench session in which a **mechanism** is powered, driven and made to work at all.
_Avoid_: commissioning

**Command**:
A coroutine body built by a factory method on the **mechanism** it controls and named `Mechanism.Action`.
_Avoid_: command class, action

**Binding scope**:
The lifetime a trigger binding is torn down with: an **opmode**'s Driver Station selection, or the **command** it was made inside.
_Avoid_: binding lifetime

### The log

**Signal**:
One named value written to the log over time; its unit lives in the entry's metadata, not in its name.
_Avoid_: topic, field, key

**Command timeline**:
The three **signals** that together say which **commands** ran, in what order: a per-loop snapshot of the running tree, the transitions between snapshots, and the snapshot keyed by **mechanism**.
_Avoid_: command log

**Wake-to-wake delta**:
The time between one robot loop waking and the next, the only measure that sees a swallowed iteration.
_Avoid_: loop time, cycle time

**Epoch**:
Either the clock a timestamp is measured against (vision and odometry must share the monotonic one), or one named segment of a loop's work in the framework's timing dump.
_Avoid_: time base

### Driving

**Module angle**:
Where a swerve module is pointing, as read from the steer motor's own encoder after **seeding**.
_Avoid_: azimuth, steer angle

**Module position**:
How far a module's wheel has rolled, together with its **module angle**; a different quantity from module angle, not a longer name for it.
_Avoid_: wheel distance

**Module target**:
The requested wheel speed and **module angle** for one module.
_Avoid_: module state, setpoint

**The flip**:
Turning a path authored for one alliance into the other alliance's version of it, by a rotation about field centre, applied once when the follower is built.
_Avoid_: mirror, alliance transform

**The mirror**:
Turning a path drawn for one side of the field into the other side's version of it by a reflection, chosen by a tunable rather than by the Driver Station.
_Avoid_: flip

**Driver perspective**:
The driver's *forward*, toward the field half they are not standing in; the field frame is the same whichever alliance drives, so one alliance's stick input is rotated 180° every loop. Not **the flip**.
_Avoid_: field-oriented forward

**Driver heading**:
The field heading teleop drives by: the gyro plus an offset, never the pose estimate, so vision cannot move a driver's forward. Until set it assumes the robot was switched on facing away from its driver on the alliance the Driver Station shows now; an auto's `resetPose` or the driver's start button (**rezero**) sets it, and an alliance change after that does not.
_Avoid_: boot pose, field-relative heading

**Heading hold**:
Teleop keeping the raw gyro yaw while the driver translates with the right stick released, captured once the robot turns slower than 10°/s or 0.25 s after release. It holds gyro yaw, not the **driver heading** or the estimate, so neither a **rezero** nor vision turns the robot; a shove that turns the robot further than the clip drags the target with it. Any right stick, no translation, or leaving teleop clears it, and it never carries over from auto.
_Avoid_: heading lock, snap

**Along-track and cross-track error**:
The path follower's pose error rotated into the path's own heading: along-track is ahead of or behind the plan (running late), cross-track is to the side of it (steering and heading problems).
_Avoid_: x error, y error

**Path clock**:
The time a path follower samples its **planned path** at. It runs at the wall clock's rate, stops while the robot is knocked too far off the path, so the setpoint waits for the robot instead of running round a bend without it, and after a pause ramps its rate back up from the robot's own progress, so the setpoint's speed is one the robot can reach. It is not wall time less paused time: a ramp also falls behind.
_Avoid_: path timer, elapsed time

**Planned path**:
A path as the planner solved it: where the robot goes, and the **wheel force** that gets it there.
_Avoid_: trajectory (that is the motion alone), auto path

**Wheel force**:
The push the planner asked of one wheel at one moment of a **planned path**, robot-relative.
_Avoid_: module force, feedforward force

**Motor model**:
What the planner knows about a drive motor and the battery behind it beyond a top speed and a top torque, so that it plans no push the rail cannot supply.
_Avoid_: motor curve, derating

**Start alignment**:
The **module angles** a **planned path** wants before it starts, so no module has to swing round under full current.
_Avoid_: pre-align, wheel pointing

**The gate**:
A season's vision code deciding whether to accept one measurement; it lives with the camera code, not in this repo.
_Avoid_: filter, rejection

**Target pose**:
Where the robot is by one structure's tags alone, so it is right against that structure even when the structure stands off the layout. Used to score on it, and the field's estimate until one of its tags is seen.
_Avoid_: relative pose, local pose

**True pose**:
Where the simulation says the robot actually is, in three dimensions, plotted against the odometry pose to make drift visible.
_Avoid_: ground truth, sim pose

**Sim world**:
The one physics space every simulated body shares; bodies in different sim worlds cannot touch.
_Avoid_: arena, field, physics world

**Field boundary**:
The walls a simulated robot cannot drive through. Not the edge of the **sim world**, which has none: a robot placed outside the walls is still in it.
_Avoid_: arena, perimeter, world edge

**Field model**:
The 3D model of the field that FIRST publishes, made to be looked at, with every part, fastener and decal in it.
_Avoid_: CAD, field mesh

**Collision model**:
The simplified shapes, drawn from the **field model**, that a simulated robot touches in the **sim world**; the **field boundary** is part of it.
_Avoid_: physics mesh, hitbox, collider

**Visible tag**:
An AprilTag a simulated camera can see: inside its view, facing it, and with no part of the **collision model** between the camera and any of the tag's four corners.
_Avoid_: unoccluded tag, tag in view

**Sub-step**:
One advance of simulated time, through which the controllers, motors and bodies all move together; several make up one robot loop.
_Avoid_: tick, physics step, iteration

**Slipping**:
A simulated wheel whose contact patch is sliding over the carpet, along the wheel or across it, because it was asked for more force than its grip allows.
_Avoid_: skidding, wheelspin, traction loss

**Rolling resistance**:
The constant effort a simulated drive wheel needs before it turns at all, standing in for both the tyre on the carpet and the friction in the gearbox.
_Avoid_: drag, damping, rolling friction

### Control

**Native units**:
What a SPARK reports and closes its loops in, unconverted: motor rotations and RPM for an encoder, volts for the analog.
_Avoid_: raw units, device units

**Position wrapping**:
Telling a position loop its sensor runs in a circle, so a target 10° away is reached by turning 10° rather than 350°; steer does it in the setpoint, not on the SPARK.
_Avoid_: continuous input

**Seeding**:
Writing the absolute sensor's angle, with the **module zero offset** applied, into the steer motor's relative encoder so its count acquires a zero.
_Avoid_: homing, zeroing

**Module zero offset**:
The per-module constant that turns a raw steer sensor reading into a **module angle**, held in this repo because the device cannot hold one.
_Avoid_: encoder offset, calibration offset

**Characterisation**:
Driving a **mechanism** with known voltages on the ground, recording what it does, and fitting feedforward gains to the log.
_Avoid_: characterization, SysId run

**Tuning**:
The short loop after **characterisation**: change a gain at the bench, watch, change it again.
_Avoid_: calibration

**Sim gains**:
The separate gains the simulation runs on, chosen so the model tracks; not a prediction of the real robot's.
_Avoid_: simulated gains, sim tuning

**Applied output**:
The duty cycle a SPARK reports it actually ran at, which times bus voltage is the volts that reached the motor; under a current limit it is less than what was asked for.
_Avoid_: requested voltage, commanded output

**Effective wheel radius**:
The radius a wheel behaves as if it has, smaller than its nominal radius and shrinking with wear, measured by spinning the robot on the spot against the gyro.
_Avoid_: wheel radius, nominal radius

### Hardware, bench and CI

**MRC API**:
The version number the SystemCore image and the WPILib build must agree on; a mismatch is a crash loop, not a message.
_Avoid_: image version, firmware version

**The preflight**:
The Gradle check every deploy runs first, which asks the image whether it accepts the build's **MRC API** version and fails the deploy if not.
_Avoid_: deploy check

**The bench Pi**:
The single SystemCore-image Raspberry Pi, with no CAN devices, that measurements and hardware CI run on; there is one, so it never gates anything.
_Avoid_: the robot, the test robot

**Tier 1**:
Plain JUnit with no `RobotBase` and no hardware, where every numeric assertion in the project lives.
_Avoid_: unit tests

**Tier 2**:
The real `Robot` constructed in process and headless, which checks the wiring (opmode registration, bindings, scheduling, telemetry) and asserts almost nothing numeric.
_Avoid_: integration tests, sim tests

**The gated workflow**:
The one CI workflow that is a required check: lint, compile and test.
_Avoid_: CI, the build

**The bench workflow**:
The hardware jobs on **the bench Pi**, never required; an unreachable bench is a skip, not a red.
_Avoid_: HIL, hardware CI

**`sim-hitl`**:
The **bench workflow** job that runs a simulation build on **the bench Pi** and checks the loop against a stored baseline. Its sibling, **`real-hal-boot`**, deploys the real robot build against an empty CAN bus and checks that it boots.
_Avoid_: hardware-in-the-loop
