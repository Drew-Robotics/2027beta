---
name: analyze-match
description: "Analyze a robot WPILOG: a match, a bench run, a sim or CI log. Use when asked what the robot did, why something went wrong on the field, what a camera saw, or to compare two runs."
---

The `.wpilog` is the whole record of a run: there is no replay. Answer from it by writing your own Python against the vendored reader beside this file, [`datalog.py`](datalog.py). Run scripts with `python -I`, keep them in the scratchpad, and pass the log path as an argument.

## Steps

1. **Get the log local.** Copy it from the robot if it is not already under `logs/` (see *Where logs live*). Done when the file opens and `DataLogReader` is truthy.
2. **List every entry**: name, type, metadata, sample count, first and last timestamp. Done when you know which signals *this* log has and how long it runs. A bench log, a sim log and a match log carry different sets.
3. **Run the known-problem checks** (see *Known problems*). Done when each finding is explained from the raw samples or named as unexplained.
4. **Bucket what the question touches** (see *Bucket, then zoom*), then read the raw samples around anything that stands out. Done when every bucket whose min or max leaves its mean has been read raw and explained.
5. **Report** in chat. For each thing you checked, state a finding or the word "clear". A signal the log does not carry is "unavailable", never "clear". Asked nothing specific, cover every heading under *What the signals mean*.

## Known problems

```bash
python3 -I .claude/skills/analyze-match/checks.py <log or folder>...
```

[`checks.py`](checks.py) looks for every problem we have already solved, and prints the findings worst first, then what was `clear` and `unavailable` in each log. Point it at a folder to see which earlier runs had the same problem. A finding is where to look, not a cause. `clear` covers that check alone. Limits marked `[guess]` have not been checked against a robot log.

**When you solve a new problem, add its check.** Write a test in `tests/test_checks.py` for a log that trips it, and give the `healthy()` log there the signals it reads. Then add a `Check` to `CHECKS`, placed by how badly the problem hurts a match. Set `needs_enable` if the signal means something different on a disabled robot, and `in_sim=False` if the simulation never moves it.

## Reading the file

```python
import mmap, sys

sys.path.insert(0, ".claude/skills/analyze-match")
from datalog import DataLogReader

with open(sys.argv[1], "rb") as f:
    reader = DataLogReader(mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ))
    entries = {}
    for record in reader:
        if record.isStart():
            start = record.getStartData()
            entries[start.entry] = start
        elif not record.isControl():
            entry = entries[record.entry]  # entry.name, entry.type, entry.metadata
```

- **Time.** `record.timestamp` is nanoseconds on the robot's monotonic clock, so a log starts at an arbitrary offset: subtract the first stamp. The file itself stores microseconds and the reader multiplies; only a hand-rolled parser sees those. `systemTime` (int64, microseconds since the epoch, every ~5 s) maps the clock to wall time.
- **Units** are in the entry's metadata as JSON, `{"unit":"rad"}`, never in the name. Measures are logged in base units: temperatures are kelvin, `LoopDelta` is seconds.
- **Signals are written on change.** A constant signal has one sample, and a sample count is a count of changes, not of loops. Hold the last value forward when you need a value at a time. The exceptions keep every write, so a gap in them is a gap in the writing: `Commands/Scheduler`, `Commands/Events/*`, `Robot/BrownedOut`, `Robot/Radio/Connected`, and each module's `DriveFaults`, `SteerFaults` and `SteerStickyWarnings`.
- **A signal that never ran has no entry at all**, not an empty one. Fewer entries than the code logs is evidence about the run.
- **Structs** carry their schema in the file under `/.schema/struct:<Name>`. Every geometry type is little-endian doubles all the way down: `Pose2d` is `x, y, radians`; `Pose3d` is `x, y, z` then quaternion `w, x, y, z`; `SwerveModuleVelocity` is `velocity, radians`; `ChassisVelocities` is `vx, vy, omega`. A `struct:Name[]` is those back to back. Read the schema from the log, then `struct.unpack`.
- **`DS:controlWord`** is the one bitfield struct, and the only enable signal. Read it as a uint64 (`getInteger() & (2**64 - 1)`): bits 0-55 opmode hash, 56-57 mode (1 autonomous, 2 teleoperated, 3 utility), 58 enabled, 59 e-stop, 60 FMS attached, 61 DS attached.
- **A camera's `Result`** is protobuf too; [`photon_result.py`](photon_result.py) decodes it.
- **`/Telemetry/Commands/Scheduler`** is protobuf, with its `FileDescriptorProto` under `/.schema/proto:protobuf_commands.proto`. `Commands/Events/*` answers most ordering questions without decoding it.

## Bucket, then zoom

A match is 30,000 loops. Split the run into about 200 time buckets and keep min, max and mean for each; a brownout dip, a swallowed loop or a CAN dropout is one sample, and it survives as a bucket whose max or min leaves its mean. Then read the raw samples in that bucket's window. Taking every Nth sample instead deletes exactly those events and reports nothing.

## Where logs live

- On the robot: `/u/logs` when a USB drive is mounted at `/u`, `/home/systemcore/logs` otherwise. `DataLogManager` probes `/u` again every 5 s and moves a log of at most 10 MB onto the stick mid-run, so check both. On the bench Pi no stick is mounted and `/home/systemcore/logs` holds its logs. Reach the robot as `systemcore@robot.local`; the bench Pi is `systemcore@192.168.1.202`.
- In simulation and tests: `logs/` in the working directory. `./gradlew commandLog` writes a scripted match there.
- The gated workflow uploads a failing run's `.wpilog` as an artifact, and the bench workflow uploads `sim-hitl`'s.
- Robot logs are mirrored to an R2 bucket once the log watcher runs; `docs/log-bucket.md` has the endpoint and the read token's location.
- A Phoenix hoot sits one level down, `<dir>/<timestamp>/<name>.hoot`. Phoenix probes `/u` once at startup, so a stick inserted mid-run takes the WPILOG and leaves the hoot behind. REVLib (alpha-9 on) writes `<dir>/REV_*.revlog` beside the WPILOG; alpha-7 wrote empty `/home/systemcore/logsREV_*.revlog` files beside the directory instead. `datalog.py` reads neither; AdvantageScope opens a revlog, and `@rev-robotics/revlog-converter` turns one into a WPILOG.

**Copy logs off promptly; the robot deletes them.** At startup `DataLogManager` deletes every `WPILIB_TBD_*.wpilog`, and below 200 MB free it deletes non-match logs oldest first until 200 MB is free or 10 files remain. Match logs are kept.

**The filename names the run; keep it.** A log is `WPILIB_TBD_<random>.wpilog` until a Driver Station has been attached for a second, then `WPILIB_<UTC yyyyMMdd_HHmmss>.wpilog`, then `WPILIB_<stamp>_<event>_<P|Q|E|T><match>.wpilog` once the FMS has been attached for 5 s with a match type. A rotated segment ends `.<n>.wpilog`. `/Telemetry/Match/*` repeats the identity inside the file only for a run that had an FMS.

**A log with no Driver Station stops after about 10 s** and looks complete. The last timestamp from step 2 is what shows it.

**`console` and `messages` carry no records on SystemCore** (measured 2026-09 on the bench Pi, in four logs including Driver-Station-attached ones). The console file `DataLogManager` tails does not exist on SystemCore, and REVLib's status text goes the same way. Stack traces and startup text are in `ssh systemcore@robot.local journalctl -u robot`, on the device only. Check the record count before quoting either entry.

## What the signals mean

Paths are the file's, with the `/Telemetry` root our backend adds. The `DS:*` entries, `systemTime`, `console`, `messages` and `/.schema/*` bypass the backend and carry no root. The names and the code that writes them are `Robot.java`, `Drive.java`, `SwerveModule.java`, `PoseEstimator.java`, `HolonomicPathFollower.java` and `CommandLog.java`; step 2's listing is the authority for what a given log holds.

**Did the robot stay healthy?**
- `/Telemetry/Robot/LoopDelta`: wake-to-wake delta, nominally 5 ms. The only signal that sees a swallowed loop.
- `/Telemetry/Robot/BatteryVoltage`, `BrownedOut`, `Can/Bus0/*`, `CpuTemp`, `SysActive`, `CommsDisableCount`, `Rail3V3/*`, `Pdh/*`: each is logged only where the platform's HAL implements it. What the platform could not source is named by a `hal-unimplemented` alert, with the signal names in `Texts`.
- `/Telemetry/Robot/Alerts/{Ids,Texts,Levels,StartTimes}`: the active alert set as parallel arrays, `Ids` as `group/id`, written when the set changes. `Alerts/Uptime` changes on every 4 Hz poll and shows the poll was alive.
- `/Telemetry/Robot/Radio/{Connected,Status}`.
- `/Telemetry/Drive/Modules/<Corner>/`: `DriveFaults`, `SteerFaults` and `SteerStickyWarnings` are the `rawBits` of REVLib's `Faults` and `Warnings`, so nonzero is the finding and those classes name the bits; `DriveCurrent`, `SteerCurrent`, `DriveTemp`, `SteerTemp`; `SteerSeeds` counts reseeds of the steer encoder from the absolute sensor, and is the only record that a SPARK reset; `SteerSeedAmbiguous` is true while the count rests on a reading near the sensor's wrap, so the angle may be about 10° off.

**Did it go where we told it?**
- `/Telemetry/Drive/Following/{AlongTrackError,CrossTrackError,HeadingError}` while a path runs, with `Setpoint` and `TimedOut`.
- `/Telemetry/Drive/Odometry/EstimatedPose` against `OdometryOnlyPose` shows what vision and slip rejection changed. `Odometry/ModuleResidual` (m/s per module, along the wheel), `ModuleSlipDetected` and `ModulesUsed` say which wheels the estimate left out each loop (ADR 0020); in sim, check them against `/Telemetry/Sim/ModuleSlip`. `/Telemetry/Sim/TruePose` exists only in simulation, and is a `Pose3d`: height, pitch and roll as well as x, y and heading.
- **Vision**: the estimate over the field, a jump in it, a tag a camera missed, a render of what a camera saw. Read [`vision.md`](vision.md) first; it has the signals and the tools that decode, plot and render them.
- `/Telemetry/Drive/Modules/DesiredStates` against `MeasuredStates`, and per corner `SteerSetpoint` against `SteerAngle` and `SteerAbsolute`. `Chassis/DesiredVelocities` against `MeasuredVelocities`.
- `/Telemetry/Auto/*`: `RoutineName`, `PlannedPath`, `Complete`, `TimeElapsed`.

**What happened, in order?**
- `DS:controlWord` for enable, disable and mode; `DS:opMode` for the opmode name; `DS:joystick<N>/*` for what the driver did.
- The command timeline: `/Telemetry/Commands/Events/{Types,Commands,Details,Timestamps}` are parallel arrays of transitions, one batch per write, and `Details` names the interrupter. `/Telemetry/Commands/Mechanisms/<Mechanism>` is the command holding each mechanism.

**What was this robot?** `/Telemetry/Metadata/*`: `GitSha`, `GitDirty`, `Branch`, `BuildTime`, the library versions, `Serial`.

**What changed since last time?** The same numbers from two logs, side by side. Write the comparison under `docs/matches/` only when a later comparison will want to read it.

*Why did auto miss?* is the second and third headings read together.

## SysId logs

A characterisation log is a WPILOG, but fitting gains from its raw columns gives plausible, wrong numbers: the analyser trims the quasistatic data before break-away, trims the dynamic data at both ends, and differentiates velocity itself. Reproduce those steps or say you did not.

The wheel-radius run is separate and needs no fit: `/Telemetry/Drive/Characterisation/{WheelRadiusYaw,WheelRadiusRoll,EffectiveWheelRadius,WheelRadiusComplete}` are written only while `measureWheelRadius` runs, and `EffectiveWheelRadius` is the answer only once `WheelRadiusComplete` is true.
