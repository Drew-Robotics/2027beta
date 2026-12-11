# REVLib and Phoenix 6 — SPARK config readback, `configure()`, SystemCore CAN, Phoenix cost

**Research for:** [Drew-Robotics/2027beta#5](https://github.com/Drew-Robotics/2027beta/issues/5)
**Date:** 2026-08-24, trimmed 2026-12-11

## Source and trust level

- **[V] Verified** — read at the time: vendordep JSON / maven metadata, vendor jar bytecode
  disassembled with `javap`.
- **[C] Claimed** — a primary source *says* so (vendor docs, changelog, a vendor employee's post),
  but it was not executed.
- **[?] Unknown** — no primary source answers it.

Every **[V]** here was read from REVLib `2027.0.0-alpha-6` and Phoenix 6 `26.50.0-alpha-1`. The
repo now pins REVLib `2027.0.0-alpha-7` and Phoenix 6 `26.70.0-alpha-2`
(`vendordeps/REVLib.json`, `vendordeps/Phoenix6-26.70.0-alpha-2.json`), and none of it has been
re-read there, so treat every tag below as **unverified at the pinned versions**. The repo's own
code confirms only what it compiles against or exercises (`Hardware.configureSpark` handles both the
throw and the returned error).

What was cut: the alpha-6 compatibility snapshot, the `wpilibYear` walk-through (CLAUDE.md owns
it), the `int busId` / `CANBus.systemcore(n)` constructors (both now take `CANPort`), SPARK sim
breakage (REVLib alpha-7 changed it), vendor availability tables and WPILib context now in
CLAUDE.md. Git has the full snapshot.

---

## 1. SPARK config readback

Readback was rejected (ADR 0004); these are the facts that made it expensive.

### 1.2 Coverage: 84 of 87 settable parameters are readable **[V]**

Determined by diffing the `SparkParameters.k*` ids referenced in `*Config.java` (87 settable)
against those in `*Accessor.java` (84 readable).

- **Write-only, not verifiable:** `kCompatibilityPortConfig`, `kDetachedEncoderDeviceID`,
  `kLimitSwitchPositionSensor` (set via `LimitSwitchConfig.limitSwitchPositionSensor(FeedbackSensor)`).
- **Read-only:** none.
- Everything else round-trips.

### 1.3 Cost: one blocking CAN round-trip per parameter, no batching **[V]**

Every getter is a direct JNI call with a parameter id. Bytecode of `getIdleMode()`:

```
getfield      sparkHandle:J
getstatic     SparkParameters.kIdleMode
getfield      SparkParameters.value:I
invokestatic  com/revrobotics/jni/CANSparkJNI.c_Spark_GetParameterUint32:(JI)I
invokestatic  SparkBaseConfig$IdleMode.fromId:(I)LSparkBaseConfig$IdleMode;
```

Natives are `c_Spark_GetParameter{Float32,Int32,Uint32,Bool}(long handle, int paramId)`. **There
is no bulk read, no `getConfig()`, no `refresh()`** — I enumerated every class in the jar and
grepped all signatures **[V]**. A full-config verify of ~84 params is ~84 separate round-trips.

REVLib's own javadoc, repeated on every accessor field **[C]**:

> NOTE: This uses calls that are blocking to retrieve parameters and should be used infrequently.

**[?] Nobody publishes a per-call latency number, and it is not clear whether the native layer
caches.** Two hints that *some* caching exists: the 2026.0.0 changelog lists "[SPARK] Java/C++:
Fixes bug causing stale parameter reads", and 2026.0.2 added "Fetches status periods from device
on object creation". Timeouts are tunable via `SparkBase.setCANTimeout(int ms)` and
`setCANMaxRetries(int)`. **This is the one number that could still invalidate the design — measure
it on real hardware before we build on it.**

### 1.4 Sharp edge: reads return no error, and errors are per-thread **[V]**

The getters return the raw value with **no `REVLibError`**. A timed-out read returns whatever the
native layer produces (likely `0`/`false`) — **indistinguishable from a legitimately-zero
parameter.** You must call:

```java
public REVLibError SparkBase.getLastError()
```

whose javadoc says it is "meant to be called immediately following another call that has the
possibility of returning an error", and that errors are tracked **per-thread, across all devices
on that thread**. A verify loop that reads 84 params and checks `getLastError()` once at the end
only ever sees the last error. **Check it after every read, on one thread.**

### 1.5 Sharp edge: the desired config object cannot be read back **[V]**

```java
// com.revrobotics.config.BaseConfig
protected java.lang.Object getParameter(int);
protected void putParameter(int, int);
public java.lang.String flatten();
```

`getParameter` is `protected`; `SparkBaseConfig` has zero getters, only fluent setters. Config
objects are a write-only sparse map. `flatten()` is public but returns an undocumented native wire
format — do not build on it.

**Design consequence, and it is a real constraint:** we cannot iterate a `SparkMaxConfig` to
auto-derive the verify list. Our own desired-value structure has to be the source of truth,
feeding both the setter chain and the comparison. Two places to keep in sync, by construction.

REV frames config objects as intentionally partial **[C]**
([Configuring Devices](https://docs.revrobotics.com/revlib/configuring-devices)):

> All parameters in a configuration are optional... configuration classes are not intended to
> represent the device's complete configuration.

Which is fine for us: "desired config" is exactly the subset we set, and exactly the subset to verify.

### 1.6 Sharp edge: use a float tolerance, not `==` **[V]**

Values traverse `float32` natives (`c_Spark_GetParameterFloat32`) into Java `double`. Exact
equality on PID gains will produce phantom mismatch alerts. Worse,
`getOpenLoopRampRate()` / `getClosedLoopRampRate()` apply a `1.0/value` reciprocal on read, which
compounds the error.

---

## 2. `configure()` semantics

### 2.2 `configure()` THROWS — it does not just return an error **[V]**

Verbatim from `SparkBase.java`:

```java
REVLibError status = REVLibError.fromInt(CANSparkJNI.c_Spark_Configure(
    this.sparkHandle, config.flatten(),
    resetMode == ResetMode.kResetSafeParameters,
    persistMode == PersistMode.kPersistParameters));

if (status != REVLibError.kOk) {
  // Check if fatal error
  if (status == REVLibError.kTimeout
      || status == REVLibError.kCannotPersistParametersWhileEnabled) {
    return status;
  }
  throw new IllegalStateException(REVLibJNI.c_REVLib_ErrorFromCode(status.value));
}
return status;
```

**Only `kTimeout` and `kCannotPersistParametersWhileEnabled` are returned.** Everything else —
`kInvalidCANId`, `kParamInvalidValue`, `kFollowConfigMismatch`, `kCANDisconnected`,
`kDuplicateCANId` — throws an unchecked `IllegalStateException`.

This is the most architecture-relevant finding after the accessor itself. If our boot path
configures N modules in a loop, **one unplugged SPARK aborts the whole loop and takes down
`Robot`'s constructor** — which defeats the entire point of "alert, don't crash". Every `configure()` call
must be individually wrapped in try/catch, with the catch feeding the same alert path as a verify
mismatch.

`configureAsync()` returns `kOk` immediately and does not throw, but surfaces errors only on the
Driver Station and gives us nothing to verify against synchronously. Not useful for boot config.


---

## 6. SystemCore CAN

### 6.6 SystemCore CAN bus behaviour — affects both vendors **[C]**

This is vendor-independent and shapes how we lay modules out across buses.

**Naming and count.** `can_s0`–`can_s4` (SystemCore), `can_d0`–`can_d19` (Motioncore). The roboRIO
`"rio"` bus name no longer works (SystemcoreTesting #162, CTRE staff).

**CAN FD is live** at 5 and 8 Mbps as of July–Aug 2026 (#342/#343), having been off in early alphas.

**Buses share SPI controllers pairwise, and small frames are the limiter — not bandwidth.**
SystemcoreTesting **#342** (closed, filed by CTRE) measured frame drops at high utilization.
Baseline: the roboRIO native bus and a CANivore on SystemCore both drop **zero** frames at 100%.
Final verified SystemCore state on beta13:

| Config | Result |
| --- | --- |
| CAN 2.0B, 8-byte, S3+S4 @ 100% | No dropped frames |
| CAN FD 5 Mbps, one bus, 64-byte @ 100% | No drops |
| CAN FD 5 Mbps, one bus, 16-byte @ 100% | No drops |
| CAN FD 5 Mbps, one bus, **8-byte** | **Drops start at 85%** |
| CAN FD 5 Mbps, **S3+S4**, 64-byte @ 100% each | No drops |
| CAN FD 5 Mbps, **S3+S4**, 16-byte | **Drops start at 52% each** |
| CAN FD 5 Mbps, **S3+S4**, 8-byte | **Drops start at 43% each** |

Root cause per Limelight: a hard **frames-per-second ceiling per SPI bus** (~12.5k fps FD), largely
independent of bitrate. Vendor design guidance, verbatim:

> the #1 goal has always been robot subsystem separability (eg DT, intake, indexer, shooter,
> endgame all on their own buses…). **There will be frame rate considerations dependent on robot
> can bus configuration** … I think recommendations such as **"Keep FD on even-numbered buses
> only"** are reasonable.

**Design consequence for us:** bus headroom is *not* a per-bus independent budget — S3 and S4 halve
each other. Eight SPARKs plus a Pigeon2 is small traffic, so this is unlikely to bite, but if we
ever split the drivetrain across buses, pair them with the SPI sharing in mind rather than assuming
S0–S4 are independent.

**CAN hardware timestamps are not from the hardware — SystemcoreTesting #122, open as of 2026-08.** The
`mcp251xfd` driver replaces the hardware timestamp with `ktime_get_raw()` at driver-receive time,
giving *"nondeterministic latency between the actual reception time and the reported timestamp."*
This degrades any latency compensation built on CAN timestamps — relevant if we ever do
timestamp-based odometry fusion. Note this also undercuts the value of Pigeon2 signal timestamps
and of REVLib's new `Signal.getTimestamp()`.

**Adjacent, open as of 2026-08 (#352):** SystemCore's own `diagnosticsprocess` (Limelight's, *not* Phoenix's)
burns ~60% of a core and causes *"observable spikes in robot loop times"*, measured with a program
that does nothing but time a single `setControl` call. Being reduced (500 Hz → 50 Hz NT updates),
not yet closed. **If we see loop-time spikes on real hardware, suspect this before suspecting our
own code.**

**[?] CAN termination on SystemCore is undocumented** — no issue, README line, or doc in the repo
discusses it.


---

## 8. Phoenix 6 Pigeon2

### 8.4 Cost of depending on Phoenix only for a gyro

This turned out to be the most expensive part of the Pigeon2 decision, and it is **not** disk space.
Nothing here is a blocker, but three defaults need explicit overriding.

**Disk: ~9.9 MB unzipped [V].** The compressed classifier zips unpack to:

| File | Bytes |
| --- | --- |
| `libCTRE_Phoenix6.so` | 4,091,808 |
| `libCTRE_PhoenixTools.so` | 4,942,392 |
| `wpiapi-java-26.50.0-alpha-1.jar` | 891,485 |
| **Total** | **≈ 9.9 MB** |

For a device with one constructor and a yaw signal. A large share of `PhoenixTools` is a **complete
embedded diagnostic-server web UI** (HTML/CSS/JS, device tables, firmware-flash progress bars).

**~10 background threads, started implicitly [V].** CTRE's `Unmanaged.loadPhoenix()` javadoc:

> **Calling this function will load and start the Phoenix background tasks.** … This function does
> NOT need to be called if you are using any of the Phoenix CAN device classes.

So constructing a `Pigeon2` starts them. CTRE never enumerates them, but `strings` on the shipped
`linuxsystemcore` `libCTRE_PhoenixTools.so` shows the `std::thread` entry points **[V]**:

```
ctre::phoenix::diagnostics::PhoenixDiagnosticsServer::StartThread
ctre::phoenix::diagnostics::{Control,Plotter}
ctre::phoenix::platform::can::HootLogger::Start
ctre::phoenix::platform::can::LoggerManager
ctre::phoenix::platform::can::NetworkStateManager::StartThread
ctre::phoenix::platform::can::BusMgr::StartThreads       (two lambdas)
CtreDeviceInterface
ctre::phoenix::legacy::diagnostics::{Control,Plotter}
```

**Hoot logging auto-starts on SystemCore — the default differs from every other platform [V].**
`SignalLogger.enableAutoLogging` javadoc, 26.50.0-alpha-1:

> **Auto logging is enabled by default on the Systemcore** and disabled by default on other systems.
> When auto logging is enabled, logging is started by any of the following (whichever occurs first):
> It has been at least 1 second since program startup … and the robot is enabled. It has been at
> least 5 seconds since program startup … and the Driver Station is connected to the robot (if on a
> Systemcore).

A Pigeon2-only program therefore **writes `.hoot` files to disk within 1–5 s of every boot, one per
CAN bus**, unless we call `SignalLogger.enableAutoLogging(false)`. Binary strings confirm the
disk-pressure handling ships (*" MB, old hoot logs will be deleted."*). The 2026 prose docs still
describe the old roboRIO-only behavior — the alpha javadoc supersedes them.

**Diagnostic HTTP server auto-starts, costs 0–5% CAN [V].** From
`v6.docs.ctr-electronics.com/en/latest/docs/troubleshooting/running-diagnostics.html`:

> **Phoenix Diagnostics will automatically run assuming you have instantiated a CTR Electronics
> device in your robot program.** … Note: The ID of the device does not need to be valid to run
> diagnostics.

Port 1250. From `docs/migration/canbus-utilization.html`: *"Using Phoenix API will automatically
start up a diagnostic server which adds a **constant 0-5% total CAN bus utilization**."*

Kill switch, present in 26.50.0-alpha-1 **[V]** — `Unmanaged.setPhoenixDiagnosticsStartTime(double)`:

> A value of 0 will start the server immediately. **A negative value will signal the server to
> shutdown or never start.**

Caveats: documented only in generated javadoc, never on the prose site; **absent from the C++
`ctre::phoenix::unmanaged` namespace** (Java/Python only); no build flag. Disabling it breaks Tuner
X — whose SystemCore fallback was itself a listed known issue.

**Pigeon2's own CAN load [C]:** default `Yaw` rate 100 Hz; documented whole-device utilization
3.1% (CAN 2.0) / 1.3% (CAN FD). `optimizeBusUtilization()` drops unrequested signals to 4 Hz, but
its javadoc warns it *"will wait up to 0.100 seconds (100ms) for each signal"* — a real startup cost
if applied naively.

**Licensing: free, confirmed [V].** `docs/licensing/what-is-licensing.html`:

> **All supported Phoenix 6 devices can freely use the Phoenix 6 API.** Licensing a device can
> enable additional features…
> Note: **Using Phoenix 6 simulation with Pro features does not require licensing.**

Every core IMU reading — yaw/pitch/roll, angular velocity, accel, quaternion, mount calibration,
faults — is free. Pro-gated items that touch a Pigeon2 (time-synced signal publishing, device
timestamps) **additionally require a CANivore**, which we do not have. Non-issue.

**[?] Native library load / JNI init time is still unquantified.** CTRE documents nothing;
`ParentDevice` extends `CtreJniWrapper`, which has zero javadoc. The only documented startup delays
are the 1 s/5 s logger auto-start and `optimizeBusUtilization`'s 100 ms/signal.

In sim, `Pigeon2` registers an `HAL.SimPeriodicBeforeCallback` and a list of
`org.wpilib.simulation.CallbackStore` **[V]** — cheap, and sim-only.

