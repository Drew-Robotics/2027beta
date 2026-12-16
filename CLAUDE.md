# 2027beta

Team 8852's 2027 SystemCore swerve drive base. Read the relevant ADR before
changing code.

## WPILib 2027

This is a major API rewrite. Check `~/dev/allwpilib` instead of copying online
examples.

- Package root: `org.wpilib`, not `edu.wpi.first`.
- `ChassisSpeeds` is now `ChassisVelocities`.
- `SwerveModuleState` is now `SwerveModuleVelocity`.
- `vxMetersPerSecond` and `vyMetersPerSecond` are now `vx` and `vy`.
- `MathUtil` moved to `org.wpilib.math.util`; `LinearSystemId` is now `Models`.
- `CANBus` is now `CANPort`; the maven artifact `commands3-java` is now
  `commandsv3-java`. The `org.wpilib.command3` package name did not change.
- Geometry constants lost the `k` prefix: `Rotation2d.kZero` is `ZERO`, `kPi` is
  `PI`, `kCCW_Pi_2` is `CCW_PI_2`.
- `Sendable`, `SmartDashboard`, `RobotContainer`, `Subsystem`, and several old
  command classes are gone. Mechanisms are fields on `Robot`; opmodes own
  bindings.

Field hazards that still compile:

- The WPI clock is nanoseconds, not microseconds. `RobotController.getTime()`,
  `getMonotonicTime()`, `getLoopStartTime()`, `wpi::util::Now()` and an alert's
  `activeStartTime` all changed base in alpha-7 with no change of signature, so
  a stale `Microseconds.of(...)` is off by 1000 and still compiles. `Timer`
  still answers seconds.
- The WPILOG *file* still stores microseconds. `DataLog` divides the
  nanoseconds it is given and `DataLogReader` multiplies them back, so
  `DataLogRecord.getTimestamp()` is nanoseconds, as is WPILib's `datalog.py`.
  Only a hand-rolled parser sees the microseconds on disk.
- With no Driver Station attached, `DataLogManager` pauses the WPILOG after
  about 10 s, and the file looks complete. Tests and bench runs that need the
  log must attach one.
- `Rotation2d` uses `[-0.5, 0.5]` rotations; the converted steer sensor uses
  `[0, 1)`.
- Use `SwerveDriveKinematics.toSwerveModuleAccelerations(accels, omega)`; the
  one-argument `toWheelAccelerations(accels)` sets ω to zero and drops the
  centripetal term.
- Constructors that omit the period assume 20 ms: `PIDController`,
  `ProfiledPIDController`, `SimpleMotorFeedforward`, `ElevatorFeedforward`,
  `ArmFeedforward`. Pass the loop period. Count-based filters
  (`LinearFilter.movingAverage`, `MedianFilter`) count 5 ms samples, so a window
  copied from a 20 ms robot is a quarter as long.
- Coroutine cancellation runs `whenCanceled()`, not `finally`. `whenExited()`
  runs on every exit, cancelled or not.
- Coroutine loops must be `while`; `for`, for-each and `do` loops bypass the
  missing-`yield` check.
- A test that builds no `RobotBase` logs every `Measure` as its `toString()`
  unless it registers `UnitTelemetry`'s type handler itself (see
  `PoseEstimatorTest`).

`Alert` is `org.wpilib.util.Alert`. `Alert(text, level)` generates its own id;
a duplicate `(group, id, level)` throws.

## REVLib 2027

- Use `controller.setSetpoint(...)`, not `setReference(...)`.
- Use `spark.setThrottle(...)`, not `set(...)`.
- Getters return `Signal<T>`, not plain doubles.
- `configure()` can throw or return an error. Check for both.
- Analog sensors have no zero offset. The module offset is applied in the seed.
- The SPARK constructors take an `org.wpilib.hardware.bus.CANPort`, not an int.
- `SparkBase.getBusId()` is now `SparkLowLevel.getCanPort()`.
- Conversion factors are gone outright, with no replacement: `EncoderConfig` and
  `AnalogSensorConfig` have no `positionConversionFactor`/
  `velocityConversionFactor`. Sensors report native units — motor rotations and
  RPM for the encoder, volts for the analog — so every conversion lives in
  Java. `DriveConstants.onboardGains` is the one place a gain is rescaled;
  everything in `DriveConstants` itself is per metre per second and per module
  rotation.
- `ClosedLoopConfig.positionWrappingInputRange` is gone, and
  `positionWrappingEnabled` now folds an error over **exactly one native unit**
  — one volt on the analog, one *motor* rotation on the encoder. Nothing here
  uses it: steer closes on the motor's own encoder and takes the short way by
  writing an offset (`DriveConstants.steerSetpoint`). See ADR 0008 and
  `docs/research/revlib-alpha7-units.md`.

## Vendor deps

GradleRIO refuses to configure if a vendordep's `wpilibYear` is not the exact
year string it expects. GradleRIO alpha-8 still expects `2027_alpha7`, even
though the WPILib build is alpha-8 and allwpilib's own JSONs have moved to the
beta `wpilibVersion` scheme.

Do not re-import `CommandsV3.json` from allwpilib main: upstream now declares
the beta scheme's `wpilibVersion` (`2027.1-1`) instead of `wpilibYear`, and this
GradleRIO fails on it.

The WPILib vendordep marketplace now carries a `2027_alpha7` set, and both
`REVLib.json` (alpha-9) and `Phoenix6-26.70.0-alpha-2.json` are that set's files
unedited — they declare `wpilibYear: 2027_alpha7` themselves, so re-importing
either is safe:
<https://github.com/wpilibsuite/vendor-json-repo/tree/main/2027_alpha7>

CTRE's own `jsonUrl` inside the Phoenix file still 404s; the marketplace is the
working source for it.

`photonlib.json` and `photonsam.json` come from our PhotonVision fork
(`Drew-Robotics/photonvision`, branch `gtsam-bench`), whose CI publishes them
with the maven to <https://drew-robotics.github.io/photonvision/>. They declare
`wpilibYear: 2027_alpha7` themselves, so re-importing from their `jsonUrl` is
safe, and takes whatever version the fork last published. Upstream
PhotonVision's `v2027.0.0-alpha-2` files say `2027_alpha5`; do not import those.

## Comments

Keep only short comments that explain a surprising unit, order, or workaround.
Let names and small methods explain the normal case. Do not add public-method
Javadoc or history links to code; link upstream bugs only when a workaround
needs a removal condition.

## Agent skills

### Issue tracker

GitHub issues on `Drew-Robotics/2027beta`, with native sub-issues and
blocked-by. See `docs/agents/issue-tracker.md`.

### Triage labels

The five canonical labels, each named for its role. See
`docs/agents/triage-labels.md`.

### Domain docs

Single-context: `GLOSSARY.md` and `docs/adr/` at the root. See
`docs/agents/domain.md`.

## Documents

- `docs/adr/` — architecture decisions.
- `GLOSSARY.md` — project glossary.
- `docs/agents/` — how the agent skills use the tracker, labels and docs.
- `docs/bench-runner.md` — the box the bench workflow runs on.
- `docs/commands-v3-house-style.md` — command style.
- `docs/log-bucket.md` — the R2 bucket robot logs upload to, and where its
  tokens live.
- `docs/research/` — sources and measurements.
