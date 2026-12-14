# Choreo on WPILib 2027 / SystemCore

Research for [Drew-Robotics/2027beta#6](https://github.com/Drew-Robotics/2027beta/issues/6),
re-checked for [#78](https://github.com/Drew-Robotics/2027beta/issues/78).

**Dates:** researched 2026-08-24, re-checked 2026-08-28, trimmed 2026-12-11.
**WPILib facts** are re-stamped at allwpilib `afecc1194` (`2027.0.0-alpha-8-210-gafecc1194`, the
build this repo pins). **Choreo, ChoreoLib and PathPlanner facts** are a 2026-08-28 snapshot and
were not re-fetched; treat them as unverified today.

Legend: **[V]** = verified against a primary source read directly. **[U]** = uncertain, inferred, or
a snapshot that may have moved.

What this document backs: the `.traj` v3 → `HolonomicSample` mapping in `TrajectoryLoader`, the
Choreo field dimensions in `FieldConstants`, and the choice of our own follower over ChoreoLib or
PathPlanner (ADR 0011). Section 8 backs generating paths with our Choreo fork (ADR 0019). Git has the longer 2026-08 version, including the ChoreoLib API walk-through
and the auto-selection survey that ADR 0001 settled.

---

## Summary

1. **No ChoreoLib build fits this repo.** [U, 2026-08-28] The newest release was v2026.0.3. The
   only 2027 vendordep served `2027.0.0-alpha-1` (`edu.wpi.first`, Java 17, `frcYear:
   "2027_alpha1"`). The in-flight SystemCore "transitional" release is Commands v2 only, and its
   maintainer wrote: *"Do not invest time in preparing 2027 robot code templates using this
   version."*
2. **WPILib upstreamed Choreo's data model.** [V] `org.wpilib.math.trajectory.HolonomicTrajectory` /
   `HolonomicSample` are ChoreoLib's `Trajectory` / `SwerveSample` minus the module-force inputs, by
   the stated intent of allwpilib issue #8160. WPILib also vendors Sleipnir, Choreo's optimizer.
3. **So we read `.traj` ourselves.** `choreo.trajectory`'s loading and sampling have no
   command-framework dependency, but the v2 command factories do (§3). One class reshapes `.traj`
   into `HolonomicTrajectory`; nothing else names Choreo.
4. **Choreo authors in a blue-corner frame; WPILib 2027 is field-centre with +X toward the blue
   wall** (c656bb814). Converting between them is a translation **and** a 180° rotation (§5).

---

## 1. ChoreoLib status [U, snapshot 2026-08-28]

- Releases: newest v2026.0.3 (2026-04-06). A bare tag `v2027.0.0-alpha-1` exists with no release.
- `ChoreoLib2027.json` 404s. `ChoreoLib2027Alpha.json` serves `2027.0.0-alpha-1`, hard-pinned to
  `2027_alpha1`, so the year gate refuses it.
- The `systemcore-transitional-release` branch migrated to `org.wpilib` group ids, Java 25 and
  `org.wpilib.commandsv2:commandsv2-java`. The maintainer (ChiefDelphi
  [#522484 post #4](https://www.chiefdelphi.com/t/official-choreo-systemcore-offseason-use/522484/4),
  2026-08-27) tied its release to WPILib alpha-7 and promised a Commands v3 vendordep later.
- [PR #1481](https://github.com/SleipnirGroup/Choreo/pull/1481) (the full 2027 upgrade) was open
  and unmergeable. It changes the runtime flipper to a field-centre form; the GUI and `.traj`
  remained blue-corner.

---

## 2. The WPILib 2027 types a Choreo path lands in [V]

The `ChassisSpeeds` → `ChassisVelocities` and `SwerveModuleState` → `SwerveModuleVelocity` renames
are in CLAUDE.md. `ChassisAccelerations` carries `ax`, `ay` (m/s²) and `alpha` (rad/s²), with
`toRobotRelative`/`toFieldRelative`, struct and proto.

### 2.1 Second-order swerve kinematics

```java
public SwerveModuleAcceleration[] toSwerveModuleAccelerations(
        ChassisAccelerations chassisAccelerations, double angularVelocity)
public SwerveModuleAcceleration[] toSwerveModuleAccelerations(
        ChassisAccelerations chassisAccelerations, double angularVelocity,
        Translation2d centerOfRotation)
public SwerveModuleAcceleration[] toWheelAccelerations(ChassisAccelerations chassisAccelerations)
```

The one-argument `toWheelAccelerations` sets ω = 0 and loses the centripetal term; an acceleration
feedforward must supply the current ω.

### 2.2 `HolonomicSample` and `HolonomicTrajectory`

```java
@Json
public class HolonomicSample extends TrajectorySample
    implements StructSerializable, ProtobufSerializable {
  public double time;                                                        // inherited
  @Json.Property("pose")         public Pose2d pose;                         // field-relative
  @Json.Property("velocity")     public ChassisVelocities velocity;          // field-relative
  @Json.Property("acceleration") public ChassisAccelerations acceleration;   // field-relative

  public static HolonomicSample kinematicInterpolate(
          HolonomicSample start, HolonomicSample end, double t)
  public HolonomicSample transform(Transform2d transform)
  public HolonomicSample relativeTo(Pose2d other)

  public static final HolonomicSampleStruct struct;
  //   "double time;Pose2d pose;ChassisVelocities velocity;ChassisAccelerations acceleration"
}

@Json
public class HolonomicTrajectory extends Trajectory<HolonomicSample> {
  public static HolonomicTrajectory loadFromStream(InputStream stream) throws IOException
  public static HolonomicTrajectory loadFromFile(String filename) throws IOException
  public HolonomicTrajectory transformBy(Transform2d transform)
  public HolonomicTrajectory relativeTo(Pose2d other)
  public HolonomicTrajectory concatenate(Trajectory<HolonomicSample> other)
}
```

`Trajectory<S>` gives `duration`, `getSamples()`, `start()`, `end()` and `sampleAt(double | Time)`.
Interpolation is constant-acceleration kinematic, not linear. JSON goes through `io.avaje.jsonb`
(`Jsonb.instance()`).

**`transformBy` is rigid about the first pose, not the origin.** Since 1f3695abe (#9568, first in
alpha-8) it also rotates each sample's velocity and acceleration (`HolonomicTrajectory.java:76-98`).
It still cannot express an alliance flip, which is a rotation about the field origin.

`HolonomicDriveController` is gone and WPILib has no holonomic follower; we write our own.

---

## 3. Why not ChoreoLib's v2 command factories [V]

Commands v2 still ships as `org.wpilib.command2`, so a v2 ChoreoLib would compile beside v3. There
is no bridge: neither framework references the other. A v2 `Subsystem` requirement and a v3
`Mechanism` requirement do not interlock, so two schedulers could drive the same motors with no
mutual exclusion. Only Choreo's trajectory loading and sampling are scheduler-free.

---

## 4. The `.traj` file [V, Choreo `main` and transitional branch, 2026-08-28]

- **Schema:** `TRAJ_SCHEMA_VERSION = 3` (`choreo/util/TrajSchemaVersion.java`,
  `src-core/src/spec/traj_schema_version.rs`); `.chor` is `PROJECT_SCHEMA_VERSION = 2`. ChoreoLib
  hard-fails on any other `.traj` version; `TrajectoryLoader` does the same, so a schema bump is a
  loud failure.
- **Top-level keys:** `name`, `version`, `snapshot`, `params`, `trajectory`, `events`. Inside
  `trajectory`: `config`, `sampleType` (`"Swerve"` | `"Differential"`), `waypoints`, `samples`,
  `splits`.
- **Swerve sample keys:** `t, x, y, heading, vx, vy, omega, ax, ay, alpha, fx[4], fy[4]`, rounded
  to 5 decimal places. Velocities and accelerations are field-relative.
- **Waypoints live in each `.traj`'s own `params`**, not in the `.chor` (which holds only `config`
  and `variables`). Regenerating re-optimises the same waypoints.
- **Event markers:** `{ name, from: { targetTimestamp, offset: { val } } }`. This repo does not use
  them.
- Commit both `.chor` and `.traj`, so a regenerated path is a reviewable diff.

---

## 5. Coordinate frames

**Choreo authors in a blue-corner frame.** [V] The GUI's `FieldDimensions.tsx` is
`FIELD_LENGTH = 16.541`, `FIELD_WIDTH = 8.0692`, and its field JSON declares
`"origin-fraction": [0, 0]`: origin at the blue alliance wall's right corner, +X toward red. The
`.traj` schema carries no origin.

**WPILib 2027 is field-centre, +X toward the blue alliance wall.** [V] allwpilib c656bb814 (#9590),
an ancestor of afecc1194: *"origin is at field center … +X points toward the blue alliance wall"*
(`fields/src/main/java/org/wpilib/fields/Field.java:32-33`). `OriginPosition.FIELD_CENTER` is the
default (`:43-50`), and the historical layouts were migrated (2026's tag 1 moved from
(11.878, 7.425, yaw π) to (−3.607, −3.390, yaw 0)). `Field.setOrigin` (`:351-361`) re-bases a layout
if ever needed; with the default nothing needs it. `Rotation3d`'s zero constant is `ZERO`.

**Choreo → WPILib is a translation plus a 180° rotation about centre.** With `L`, `W` the Choreo
dimensions:

| | Choreo blue-corner | WPILib 2027 field-centre |
|---|---|---|
| x | `x` | `L/2 - x` |
| y | `y` | `W/2 - y` |
| heading | `θ` | `θ + π` |
| vx, vy, omega | `vx, vy, ω` | `-vx, -vy, ω` |
| ax, ay, alpha | `ax, ay, α` | `-ax, -ay, α` |

A translation alone leaves +X pointing at red, 180° from WPILib's layouts. Each conversion should use
the dimensions its own data was drawn against: Choreo's for paths, the layout's
`field-dimensions` for tags (`16.541 x 8.069` for `2026-rebuilt-welded`). No 2027 field dimension
was published at the time of writing.

**The alliance flip is a rotation about the origin.** In a field-centre frame it is `x → -x`,
`y → -y`, heading `+ π`, vx/vy and ax/ay negated, ω and α unchanged. In a corner frame the same flip
is `L - x`, `W - y`, heading `+ π`, with vectors unchanged. Writing it as a mirror (`L - x`,
`π - heading`) is right only for a mirror-symmetric field; ChoreoLib's own
`ChoreoAllianceFlipUtil.Flipper.FRC_CURRENT` is the rotation.

**A layout has no origin key.** Its keys are `name`, `season`, `game`, `field-image`,
`field-dimensions`, `program`, `field-tags`, so a layout in the wrong frame loads without error.

---

## 6. Visualisation in simulation [V]

`org.wpilib.smartdashboard.Field2d` survives, and `FieldObject2d.setTrajectory(Trajectory<...>)`
accepts a `HolonomicTrajectory`. `HolonomicSample.struct` lets a setpoint be logged directly beside
the measured pose. ChoreoLib's own sim support was an alerts path under `SmartDashboard/ChoreoAlert`
and a trajectory-cache clear in `AutoFactory.newRoutine` under simulation; nothing we need.

---

## 7. PathPlanner, for the record [U, snapshot 2026-08-28]

| | Choreo | PathPlanner |
|---|---|---|
| Generation | Time-optimal optimisation (Sleipnir/TrajOptLib), pre-generated `.traj` | GUI Bezier splines; runtime generation and AD\* pathfinding |
| Commands v3 | Planned (one vendordep per framework) | [Issue #1177](https://github.com/mjansen4857/pathplanner/issues/1177) open, no maintainer reply |
| WPILib 2027 alignment | Its data model is what WPILib upstreamed | Own `PathPlannerTrajectory` |
| 2027 roadmap | Public ChiefDelphi roadmap | [Issue #1173](https://github.com/mjansen4857/pathplanner/issues/1173) unanswered; `2027` branch idle since 2026-07-02 |

What we give up by not using PathPlanner: on-the-fly generation and pathfinding.

---

## 8. Generating paths with our fork [measured in simulation, 2026-12-13]

Backs ADR 0019. Every number here is our simulation following a path, not a robot.

**Why a fork.** Read at Choreo `53b6e69` (51 commits past `v2027.0.0-alpha-3`), the solver gives
each wheel two independent limits: speed up to max motor speed x wheel radius, and force up to the
smaller of max motor torque / wheel radius and friction. There is no torque-speed curve, voltage,
current limit or battery sag; the last change to the drivetrain model was the friction limit in
November 2024 (#913). [V]

**What the fork adds** (`Drew-Robotics/Choreo`, branch `motor-curve-model`). Per wheel, winding
volts plus back-EMF must fit under the battery rail, less a headroom held back for the follower;
the rail is a decision variable that sags with the total electrical draw; rolling resistance and
the rotor's inertia are charged against the motor's push. Braking is not limited by it. The block
is optional and changes no schema version; without it the solver is stock.

```json
"motorModel": {
  "kt": 0.01706,               // motor N*m per amp
  "kv": 60.23,                 // motor rad/s per volt
  "windingResistance": 0.0569, // ohms
  "batteryVoltage": 12.0,      // open-circuit volts
  "batteryResistance": 0.02,   // ohms; zero holds the rail fixed
  "rollingForce": 4.134,       // N per wheel at the ground
  "driveInertia": 0.002334,    // kg*m^2 at the wheel
  "voltageHeadroom": 1.0,      // volts held back for the follower
  "currentHeadroom": 0.0       // fraction of tmax held back
}
```

The first seven are robot facts and `ChoreoProjectTest` holds them to `DriveConstants`. The two
headrooms are planner tuning and live only in the project file.

**To regenerate a path**, with the fork built (`cargo build --release -p choreo-cli` in the fork):

```
choreo-cli --chor src/main/deploy/choreo/2027beta.chor --trajectory SweepLeft --generate
```

Edit the project file with the fork's GUI or by hand. Stock Choreo's GUI drops `motorModel` on
save.

**What it buys.** Worst tracking error with the follower fed the true pose, on the prototype
branch `prototype/sim-physics`:

| Path | Generator | Duration | Along-track |
|---|---|---|---|
| Sweep | Stock, nameplate limits | 1.65 s | 0.493 m |
| Sweep | Stock, limits derated to 0.71 N*m and 4740 RPM | 1.98 s | 0.040 m |
| Sweep | Fork | 1.76 s | 0.046 m |
| 10 m sprint | Stock, nameplate | 2.38 s | 1.39 m |
| 10 m sprint | Stock, derated | 3.01 s | 0.052 m |
| 10 m sprint | Fork | 2.63 s | 0.043 m |
| 1 m hop | Stock, derated | 0.88 s | 0.013 m |
| 1 m hop | Fork | 0.75 s | 0.014 m |

A fixed 12 V rail alone changes nothing; battery sag and the losses each matter about equally.
Solves take about three times as long.

**What the follower needs to keep up.** A fork path runs every wheel at the current limit, and on
a figure eight with three full spins the same 5.98 s path tracked to 0.31 m or to 0.03 m depending
on the follower:

| Follower | Along / cross / heading |
|---|---|
| One `kA`, modules wherever they were left | 0.313 m / 0.337 m / 22.9 deg |
| Modules pointed along the first motion | 0.141 m / 0.174 m / 8.7 deg |
| + feedforward from the path's own wheel forces | 0.091 m / 0.098 m / 3.1 deg |
| + steer `kP` x3 | 0.033 m / 0.036 m / 2.0 deg |

Almost all of the error is built in the first 0.75 s. Holding back 20 % of the current in the
planner instead (`currentHeadroom`) gives 0.077 m at 6.65 s, so the follower is the better lever.

**Not established.** The losses and the 1 V headroom were fitted to our own simulation on one
path. Whether a SPARK limits braking current, and what steer `kP` the real modules take, are
unmeasured.

## Sources

- `~/dev/allwpilib` at `afecc1194`:
  `wpimath/src/main/java/org/wpilib/math/kinematics/{ChassisAccelerations,SwerveDriveKinematics}.java`,
  `wpimath/src/main/java/org/wpilib/math/trajectory/{Trajectory,HolonomicSample,HolonomicTrajectory}.java`,
  `fields/src/main/java/org/wpilib/fields/Field.java`,
  `fields/src/main/native/resources/org/wpilib/fields/frc/2026-rebuilt-welded.json`.
- allwpilib [issue #8160](https://github.com/wpilibsuite/allwpilib/issues/8160),
  [PR #8172](https://github.com/wpilibsuite/allwpilib/pull/8172),
  [PR #8185](https://github.com/wpilibsuite/allwpilib/pull/8185),
  [PR #8236](https://github.com/wpilibsuite/allwpilib/pull/8236),
  [PR #9568](https://github.com/wpilibsuite/allwpilib/pull/9568),
  [PR #9590](https://github.com/wpilibsuite/allwpilib/pull/9590).
- Choreo, read 2026-08-28 on `main` and `systemcore-transitional-release`:
  `choreolib/src/main/java/choreo/{Choreo,trajectory/SwerveSample,util/ChoreoAllianceFlipUtil,util/TrajSchemaVersion}.java`,
  `src-core/src/spec/{trajectory,traj_schema_version}.rs`,
  `src/components/field/svg/fields/{FieldDimensions,JSONFieldImage}.tsx`;
  [releases](https://github.com/SleipnirGroup/Choreo/releases);
  [ChiefDelphi #522484](https://www.chiefdelphi.com/t/official-choreo-systemcore-offseason-use/522484).
- This repo: `src/main/deploy/choreo/{2027beta.chor,*.traj}`.
- PathPlanner [issue #1173](https://github.com/mjansen4857/pathplanner/issues/1173),
  [issue #1177](https://github.com/mjansen4857/pathplanner/issues/1177).
