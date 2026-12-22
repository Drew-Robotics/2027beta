# SystemCore: build, deploy, supervision and performance profiling

Research for [Drew-Robotics/2027beta#9](https://github.com/Drew-Robotics/2027beta/issues/9).

**Date:** 2026-08-24. **Trimmed and re-checked** against allwpilib `afecc1194` and GradleRIO
`2027.0.0-alpha-8` (the versions `build.gradle` pinned before beta 1): the alpha-6 plugin snapshot, the local-publish
workflow, the TimedRobot challenge and the questions later research answered were removed.

## How to read this document

Every claim is tagged:

- **[VERIFIED-DEVICE]** observed on the live SystemCore image at `192.168.1.202` over SSH/HTTP on
  2026-08-24. Not re-run since; treat as unverified on the current image.
- **[VERIFIED-LOCAL]** run on the dev machine and seen.
- **[SOURCE]** read from a primary source: `~/dev/allwpilib`, a `wpilibsuite` repo, or a published
  artifact. Path given.
- **[INFERRED]** reasoning on top of the above. Treat as a hypothesis.

---

## 1. Summary

| Concern | 2027 answer |
|---|---|
| Gradle plugin | `org.wpilib.GradleRIO` `2027.0.0-alpha-8` |
| Gradle wrapper | `9.4.1`, `permwrapper` dist path (as the template) |
| Java | 25 (source/target 25; Temurin 25.0.2 on-device) |
| Maven namespace | `org.wpilib.*` (was `edu.wpi.first.*`) |
| Which WPILib | an exact frcmaven development build, `2027.0.0-alpha-8-210-gafecc1194` (§5) |
| Deploy transport | SSH + SFTP, user `systemcore` / password `systemcore` |
| What lands on device | `/home/systemcore/wpilib/classpath/*.jar`, `/home/systemcore/wpilib/third-party/lib/*.so`, `/home/systemcore/robotCommand`, `/home/systemcore/deploy/` |
| Supervision | systemd unit `robot.service`, `Restart=always`, `RestartSec=3` |
| Console | systemd journal (`journalctl -u robot`) |
| Default GC for robot code | **ZGC** (`-XX:+UseZGC`), set by GradleRIO |
| Desktop sim | `./gradlew run` |

---

## 2. The live device: what it actually is

All of this section is **[VERIFIED-DEVICE]** on the 2026-08-24 image unless marked otherwise, and
was not re-run on later images. Access used:
`ssh systemcore@192.168.1.202` with password `systemcore` (password auth only; no key installed).
`sshpass` is not installed on this machine, so I drove SSH through a small `pty`-based helper script.

```
$ uname -a
Linux robot 6.12.77-v8-16k #1 SMP PREEMPT_RT Thu Aug 13 08:47:25 UTC 2026 aarch64 GNU/Linux

$ cat /etc/os-release
NAME=LIMELIGHTOS_SYSTEMCORE_BETA
VERSION=cce35b3d110854608301a6c247e67186bdae9e45
ID=limelightos_systemcore_beta
```

Facts:

- Hostname is **`robot`**. `robot.local` resolves from this WSL2 box to `192.168.1.202` via mDNS/avahi — **[VERIFIED-LOCAL]** (`getent hosts robot.local` → `192.168.1.202 robot.local`). That matters: GradleRIO's `useDefaultSystemcoreHostName()` will work from this dev machine without any address override.
- Kernel is **`PREEMPT_RT`** — a real real-time kernel, not just `PREEMPT`.
- Hardware: `Raspberry Pi 5 Model B Rev 1.0`, 4 cores, 8 GB RAM (`7415 MB` free at rest), NVMe root (`/dev/nvme0n1p5`, 6.8 G, 22 % used).
- CPU governor `ondemand`, current freq 2.4 GHz.
- `/proc/cmdline` has **no `isolcpus`, no `nohz_full`, no CPU affinity partitioning**. It does have `cgroup_disable=memory` (so no memory cgroup accounting) and `pcie_aspm.policy=performance`.
- `/proc/sys/kernel/sched_rt_runtime_us` = `950000` — the standard RT throttle: RT tasks can consume at most 95 % of each second. A runaway RT thread cannot fully lock the box.
- `ulimit -r` in an interactive SSH session is **`0`** — a plain SSH login cannot raise RT priority. RT priority for the robot comes from the systemd unit (see §4).
- User `systemcore` (uid 105) is in `sudo` and has **passwordless sudo** (`sudo -n true` succeeds).
- Java on device: **`openjdk 25.0.2 2026-01-20 LTS, Temurin-25.0.2+10`**, and it is a **full JDK**, not a JRE — `javac`, `jcmd`, `jfr`, `jmap`, `jstack`, `jhsdb`, `jconsole`, `jlink` are all present in `/usr/lib/jvm/bin`.
- `perf`, `async-profiler` and `bpftrace` are **not** installed. `strace` and `htop` are.

### Running services (the SystemCore "OS")

The image is LimelightOS. Enabled units include `robot.service`, `mrccomm.service`,
`elastic_dashboard.service`, `apache.service`, `llttyd.service`, `blocks.service`,
`powerdistribution.service`, `radiodaemon.service`, `expansionhubdaemon.service`, `docker.service`,
`hailort.service` and ~20 `limelight_*` services (CAN bus process/sniffer/watchdog/loadmon,
vision servers, IO daemon, package manager, update manager, access point, dnsmasq).

`mrccomm` is the DS communications daemon (`/usr/bin/MrcCommDaemon`), listening on TCP **1740** and
**1741** — the roboRIO's `FRC_NetworkCommunications` equivalent. `mrclib` is its client library and is
a real Gradle dependency of WPILib (`org.wpilib.mrclib:mrclib-cpp`, pinned in this repo's
`build.gradle` as `wpi.versions.mrcLibVersion`) **[SOURCE]**. The image's `libMrcLib.so` must accept
the build's MRC API version: see `systemcore-smoketest.md` §3.

### The web dashboard at `http://192.168.1.202/`

- Apache (`httpd`) serves `/var/www/html`, a React SPA whose `<title>` is **`Limelight`**. It is the Limelight web UI, extended for SystemCore, not a WPILib-authored page. All unknown paths 200 (SPA fallback), so probing endpoints from the outside tells you nothing.
- The backing API is **gunicorn on port 9001** (`gunicorn --timeout 60 -b 0.0.0.0:9001 main:app`, running as root).
- The dashboard is where you **set the team number** and **install packages** ("Add Package" card, `.ipk` files) — per `wpilibsuite/SystemcoreTesting/README.md` **[SOURCE]**. Elastic and AdvantageScope Lite ship as installable packages; the README says they will be pre-baked into the OS soon.
- `elastic_dashboard.service` is already running on this unit: it is literally `python3 start_elastic.py`, a `http.server.SimpleHTTPRequestHandler` on port **5803**, serving `/usr/local/bin/elastic`. **[VERIFIED-DEVICE]** AdvantageScope is **not** installed on this unit.
- `llttyd.service` gives a **web terminal on port 4901** (`ttyd`), auto-logged-in as `systemcore`. That is a usable escape hatch when SSH is inconvenient.
- Vision/telemetry ports 5800–5837 are bound by `visionserver*` processes.
- NetworkTables port **5810** is *not* bound right now, because no robot program is running.

Per `SystemcoreTesting/README.md` **[SOURCE]**, the canonical addresses are:
`10.TE.AM.2` (Ethernet/radio), `172.26.0.1` (USB from Windows), `172.27.0.1` (USB from Linux/macOS),
`172.30.0.1` (built-in AP, SSID `SYSTEMCORE` / password `PASSWORD`). Our unit is additionally on the
LAN at `192.168.1.202`.

---

## 3. The Gradle setup

### 3.1 The plugin

GradleRIO survived; it moved namespace to `org.wpilib.GradleRIO`, source at
`github.com/wpilibsuite/GradleRIO`, package `org.wpilib.gradlerio`. It applies `org.wpilib.DeployUtils`
and takes vendordep handling from `org.wpilib:native-utils` (`2027.14.3` under GradleRIO alpha-8).
**[SOURCE]** The authoritative project template is `wpilibsuite/vscode-wpilib`,
`resources/gradle/java/build.gradle`; this repo's `build.gradle` starts from it and comments each
departure.

Renames vs. 2025, all confirmed in source:

| 2025 | 2027 |
|---|---|
| `edu.wpi.first.GradleRIO` | `org.wpilib.GradleRIO` |
| `roborio(getTargetTypeClass('RoboRIO'))` | `systemcore(getTargetTypeClass('SystemCore'))` |
| `frcJava(... 'FRCJavaArtifact')` | `wpilibJava(... 'WPILibJavaArtifact')` |
| `frcStaticFileDeploy` | `wpilibStaticFileDeploy` |
| `project.frc.getTeamNumber()` | `project.wpilib.getTeamNumber()` |
| `roborioDebug` / `roborioRelease` configurations | `systemcoreDebug` / `systemcoreRelease` |
| `wpi.platforms.roborio` (`linuxathena`) | `wpi.platforms.systemcore` (`linuxsystemcore`) |
| deploy dir `/home/lvuser` | deploy dir `/home/systemcore` |

### 3.2 The year gate

`settings.gradle` resolves the plugin from the WPILib-installer maven at `~/wpilib/<wpilibYear>/maven`
before the plugin portal (offline-first), and `.wpilib/wpilib_preferences.json` carries the same year.

native-utils validates every vendordep's `wpilibYear` with an exact string comparison and throws
`InvalidVendorDepYearException` ("Vendor Dependency %s has invalid year %s. Expected to be %s.").
GradleRIO alpha-8 still hard-codes the expected year as `2027_alpha7` (`WPIExtension.<init>`, read with
`javap`), even though allwpilib main's own vendordep JSONs, including `commandsv3/CommandsV3.json`,
now say `2027_beta1`. So `vendordeps/CommandsV3.json` keeps `2027_alpha7`, and re-importing it from
allwpilib main fails the build on the year. **[SOURCE]**

### 3.3 Vendordep tooling

Handled by native-utils, not GradleRIO **[SOURCE]**:

- Default folder is **`vendordeps`** relative to the project root (property
  `nativeutils.vendordep.folder.path` overrides it, with a warning).
- Install task: **`gradlew vendordep --url=<url>`**, or `FIRSTLOCAL/Filename.json` to pull from the
  installed WPILib home folder.
- Errors are first-class: `ConflictingVendorDependencyException`, `DuplicateVendorDependencyException`,
  `InvalidVendorDepYearException`, `MissingRequiredVendorDependencyException`,
  `MissingVendorDependencyPlatformException`.
- Platform strings: `linuxsystemcore`, `linuxarm64`, `linuxx86-64`, `windowsx86-64`, `windowsarm64`,
  `osxuniversal`.

Commands v2 and v3 are **vendordeps, not core deps**: `wpi.java.deps.wpilib()` does not include them.
`CommandsV3.json` uses `version: "wpilib"` (track the WPILib version), has empty `mavenUrls`/`jsonUrl`
because it ships in WPILib's own maven, declares `conflictsWith` Commands v2, and is Java-only.

### 3.4 Maven coordinates

All artifacts are `org.wpilib.<artifactname>`; Java jars get a `-java` suffix, native zips `-cpp`,
classifier `{os}{arch}` plus `static`/`debug`. Repos are `https://frcmaven.wpi.edu/artifactory/release/`
and `.../development/`. **[SOURCE]** `MavenArtifacts.md`.

`wpi.java.deps.wpilib()` injects the core jars (`wpilibj`, `wpimath`, `wpiutil`, `wpinet`, `ntcore`,
`hal`, `datalog`, `cscore`, `cameraserver`, `apriltag`, `wpiunits`, `epilogue-runtime`, `annotations`,
`drivers`, OpenCV, avaje-jsonb, EJML, quickbuf). `wpi.java.deps.wpilibAnnotations()` is the
annotation-processor path, and includes `org.wpilib:javac-plugin-java`. The JNI zips exclude
`mrclib-cpp` on `linuxsystemcore`, because the image ships `libMrcLib.so`. **[SOURCE]**
`WPIJavaDepsExtension.java`, as of 2026-08-24.

---

## 4. How deploy works, mechanically

### 4.1 Transport and target

`SystemCore` extends `WPIRemoteTarget` and creates SSH deploy locations. **[SOURCE]**
`GradleRIO/src/main/java/org/wpilib/gradlerio/deploy/systemcore/SystemCore.java`:

```java
setDirectory("/home/systemcore");
setMaxChannels(4);
setTimeout(7);
getTargetPlatform().set(NativePlatforms.systemcore);   // "linuxsystemcore"

private String username = "systemcore";
private String password = "systemcore";

public void setTeam(int team) {
    setAddresses(
        "10." + (team / 100) + "." + (team % 100) + ".2",       // 10.TE.AM.2
        OperatingSystem.current().isWindows() ? "172.26.0.1" : "172.27.0.1",  // USB
        "172.30.0.1");                                          // built-in WiFi AP
}
public void useDefaultSystemcoreHostName() { this.addAddress("robot.local"); }
public void useCustomSystemcoreHostName(String hostName) { this.addAddress(hostName); }
```

Each address becomes an `SshDeployLocation` (user/password baked in, IPv6 off). Two extra
locations are also registered: `FirstDsDeployLocation` and `NiDsDeployLocation` — these ask the
running Driver Station (the 2027 "FIRST" DS or the legacy NI DS) for the robot's current IP, the
2027 equivalent of the old "ask the DS where the RIO is" trick. **[SOURCE]**

So: **deploy is plain SSH/SFTP over TCP 22, plus shell commands.** No FTP, no `nc`, no custom
protocol. This is a real simplification vs. the roboRIO. Confirmed on the device: `sshd` is the only
thing on port 22 and password auth works. **[VERIFIED-DEVICE]**

Two guardrails exist: `FMSConnectedException` ("You can't deploy code while connected to the FMS!
Ask the FTA to allow you to tether your robot.") and `RobotNotConnectedToDsException`. **[SOURCE]**

### 4.2 Deploy stages

`DeployStage` is an ordered enum; artifacts register into a stage. Observed stages and their commands
**[SOURCE]** (`RobotProgramKillArtifact.java`, `RobotProgramStartArtifact.java`):

1. **ProgramKill** — `sudo systemctl stop robot 2> /dev/null`
2. **FileDeploy** — SFTP the jars, the `.so`s, `robotCommand`, `robotCommand.args`, and `src/main/deploy/**`
3. **ProgramStart** — `sudo systemctl enable robot 2> /dev/null`, then `sudo systemctl start robot 2> /dev/null`, then `sudo sync`

Passwordless sudo for `systemcore` (verified on-device) is what makes stages 1 and 3 work.

### 4.3 What lands where

**[SOURCE]** `WPILibJavaArtifact.java` and `WPILibDeployPlugin.java`:

```java
// WPILibJavaArtifact
public static final String CLASSPATH_PATH = "/home/systemcore/wpilib/classpath";
// WPILibDeployPlugin
public static final String LIB_DEPLOY_DIR  = "/home/systemcore/wpilib/third-party/lib";
```

| Path | Contents |
|---|---|
| `/home/systemcore/wpilib/classpath/` | the project jar + every runtime-classpath jar, individually. `deleteOldFiles = true` |
| `/home/systemcore/wpilib/third-party/lib/` | JNI/native `.so` files, unzipped from the `systemcoreRelease`/`systemcoreDebug` configurations (`**/*.so*`, excluding `*.so.debug`) |
| `/home/systemcore/robotCommand` | the launch script systemd runs |
| `/home/systemcore/robotCommand.args` | JVM `@argfile` |
| `/home/systemcore/deploy/` | `src/main/deploy/**` static files |

The Java deploy is a **classpath deploy of many jars**, not a fat jar: this project uses the
`application` plugin with `deployArtifact.configureApplication(application)`, and the runtime classpath
is enumerated into the args file. **[SOURCE]**

### 4.4 `robotCommand` and the garbage collector

`robotCommand` is a one-liner, `/usr/bin/java @/home/systemcore/robotCommand.args`, and the args file
holds `-Djava.library.path=/home/systemcore/wpilib/third-party/lib`, the `--add-opens` /
`--enable-native-access` flags Commands v3's continuations need, the GC flags, `-cp` with every
deployed jar, and the main class. **[SOURCE]** `RobotCommandArtifact.java`, `WPILibJavaArtifact.java`.
Debug mode appends `-XX:+UsePerfData -agentlib:jdwp=...`.

GradleRIO's default collector for the deployed program is **ZGC**: `WPILibJavaArtifact.<init>` does
`getstatic GarbageCollectorType.ZGC; putfield gcType`, re-checked in the alpha-8 jar. **[SOURCE]** The
`GarbageCollectorType` enum also offers `G1` (`MaxGCPauseMillis=1 GCTimeRatio=1`), `G1_LongPause`,
`G1_Base`, `Serial`, `Parallel` and pause-goal variants; override with
`deploy.targets.systemcore.artifacts.wpilibJava.gcType = ...GarbageCollectorType.G1`. allwpilib's own
`developerRobot` writes `-XX:+UseG1GC` by hand. This project keeps the default; the measurements are
in `jvm-tuning.md`.

### 4.5 The systemd unit: supervision and restart

**[VERIFIED-DEVICE]**, `systemctl cat robot`:

```ini
# /etc/systemd/system/robot.service
[Unit]
Description=robot
After=network.target
ConditionPathExists=/home/systemcore/robotCommand

[Service]
Type=simple
User=systemcore
LimitRTPRIO=50
WorkingDirectory=/home/systemcore
ExecStartPre=/bin/bash -c '\
 timeout=15; \
 while [[ $timeout > 0 ]]; do \
   good=true; \
   for can in can_s0 can_s1 can_s2 can_s3 can_s4; do \
     if ! ip link show $can up 2>/dev/null | grep -q "state UP"; then \
       good=false; echo "$can down"; fi; \
   done; \
   if [[ $good = true ]]; then exit 0; fi; \
   sleep 1; timeout=$((timeout-1)); \
 done; \
 echo "could not find can bus interfaces"'
ExecStart=/bin/bash /home/systemcore/robotCommand
Restart=always
RestartSec=3
TimeoutStopSec=1

[Install]
WantedBy=multi-user.target

# /etc/systemd/system/robot.service.d/override.conf
[Service]
ExecStartPre=
ExecStartPre=/bin/bash -c 'echo "Waiting for CAN adapters (30s)..."; for i in $(seq 1 30); do ls /sys/class/net/can_s* >/dev/null 2>&1 && exit 0; sleep 1; done; echo "No CAN adapters found, starting robot anyway"; exit 0'
```

Read carefully, this says a lot:

- **`LimitRTPRIO=50`** — the robot process may use RT priorities up to 50. That is exactly the CAN HAL thread's priority (§6). A robot program cannot ask for 51+.
- **`Restart=always`, `RestartSec=3`** — a crashed or exiting robot program restarts after 3 s, forever. There is no restart-rate limiter configured, so a crash loop will hammer at 1/3 Hz.
- **`TimeoutStopSec=1`** — one second to exit on `systemctl stop` before SIGKILL.
- **`ConditionPathExists=/home/systemcore/robotCommand`** — the unit no-ops cleanly on a device that has never been deployed to. That is exactly the state of our device now (`Active: inactive (dead)`, `Condition: start condition unmet`). **[VERIFIED-DEVICE]**
- **`ExecStartPre` waits for CAN.** The base unit waits up to 15 s for `can_s0..can_s4` to be `state UP`. **Someone on this device has already installed a drop-in override** that replaces it with a 30 s wait that gives up gracefully and starts anyway — almost certainly because this unit is a bare Pi 5 with no CAN hardware. Worth knowing before we blame startup delays on our code. **[VERIFIED-DEVICE]**
- `WorkingDirectory=/home/systemcore` — so relative paths in robot code (e.g. `Filesystem.getDeployDirectory()` fallbacks) resolve there.

### 4.6 Console and logs

There is no `/var/log/robot` and no `riolog` equivalent (`RioLogPlugin` is commented out in
`WPILibDeployPlugin`). **Robot console output goes to the systemd journal**:
`journalctl -u robot -f` (live), `-b` (this boot), `-n 200 --no-pager`. Journald storage is persistent.
The ttyd web terminal on port 4901 is the fallback. **[VERIFIED-DEVICE]** Where WPILOG files land is
in `vendor-log-paths.md`.

### 4.7 Deploy from allwpilib's own `developerRobot`

`developerRobot` builds against the allwpilib sources and deploys with `deployJava`, to
`/home/systemcore/wpilib/allwpilibclasspath` (not `.../classpath`), by default over USB only. It does not
start the program; start it by hand over SSH. It is a debugging aid; `systemcore-smoketest.md` §2 has a
worked run. **[SOURCE]** `developerRobot/README.md`.

---

## 5. Which WPILib this project builds against

`build.gradle` sets `wpi.maven.useDevelopment = true` and pins an exact build from frcmaven's
development repo, `wpi.versions.wpilibVersion = '2027.0.0-alpha-8-210-gafecc1194'`, with
`wpi.versions.mrcLibVersion` set to the mrclib that allwpilib commit carries. The image's mrclib must
accept that build's MRC API version (`systemcore-smoketest.md` §3), so bump the pin and the image
together. **[SOURCE]**

`WPIMavenExtension` also offers `useWpilibMavenLocalDevelopment`, which consumes an allwpilib checkout
published to `~/releases/maven/development` (`./gradlew publish` in allwpilib). Each local publish mints
a new timestamped `2027.424242.…` version, so that route needs a dynamic version and
`cacheDynamicVersionsFor 0, 'seconds'`. The project used it before #168. **[VERIFIED-LOCAL]**

A Java-only robot project needs no cross toolchain: `systemcoreRelease` pulls prebuilt JNI zips. The
toolchain (`./gradlew installSystemCoreToolchain`) matters only for building WPILib itself or C++.

---

## 6. Real-time thread priorities

`~/dev/allwpilib/design-docs/real-time-thread-priorities.md` is **the entire document** — it is a
two-row table and nothing else. Verbatim **[SOURCE]**:

> # Real-time thread priorities
>
> | Name | Location | Priority |
> |---|---|---|
> | CAN HAL thread | hal/src/main/native/systemcore/CAN.cpp | 50 |
> | Notifier HAL thread | hal/src/main/native/systemcore/Notifier.cpp | 40 |

Confirmed in source **[SOURCE]**:

```cpp
// hal/src/main/native/systemcore/CAN.cpp:200
if (HAL_SetCurrentThreadPriority(50) != 0) {
  wpi::util::print("Failed to set CAN thread priority\n");
}
// hal/src/main/native/systemcore/Notifier.cpp:78
if (HAL_SetCurrentThreadPriority(40) != 0) {
  wpi::util::print("Failed to set HAL Notifier thread priority\n");
}
```

The mechanism, from `hal/src/main/native/systemcore/Threads.cpp` **[SOURCE]**:

```cpp
HAL_Status HAL_SetThreadPriority(NativeThreadHandle handle, int32_t priority) {
  if (priority < 0 || priority > 99) return HAL_THREAD_PRIORITY_RANGE_ERROR;
  int scheduler = priority > 0 ? SCHED_RR : SCHED_OTHER;
  ...
  pthread_setschedparam(..., scheduler, &sch);
}
```

So: **`SCHED_RR`** (round-robin), not `SCHED_FIFO`. Priority 0 means `SCHED_OTHER` (normal).

The user-facing Java API is `org.wpilib.system.Threads`
(`wpilibj/src/main/java/org/wpilib/system/Threads.java`) **[SOURCE]**:

```java
public static int getCurrentThreadPriority();

/**
 * ...Priorities range from 0 to 99 where 0 is non-real-time, 1-99 are real-time...
 * @deprecated Incorrect usage of real-time priority can lead to system lockups. Only use this
 *     function if you are trained in real-time software development.
 */
@Deprecated
public static boolean setCurrentThreadPriority(int priority);
```

Note the package move: it is `org.wpilib.system.Threads`, not `edu.wpi.first.wpilibj.Threads`.
And it is **`@Deprecated` on purpose** — WPILib is discouraging teams from touching this.

### What this means for how we structure periodic work

**[INFERRED]**, but grounded:

1. **Your robot code is not real-time.** `OpModeRobot` runs their loop on the JVM main thread at `SCHED_OTHER`. Only two WPILib threads are RT: CAN at 50 and the HAL Notifier at 40. The Notifier thread merely *signals* the alarm the main thread is blocked on; the periodic callback itself executes at normal priority. Deterministic wake-up, non-deterministic execution.
2. **The ceiling is 50.** `LimitRTPRIO=50` in `robot.service` (verified on device) caps the process. Anything you set above 50 will fail; anything you set *at* 50 competes with the CAN thread, which is a bad idea.
3. **Raising priority only works under systemd.** `ulimit -r` is `0` in an interactive SSH session (verified). If you follow the `developerRobot` README and run `sudo ~/robotCommand` by hand, RT priority requests behave differently than in production. Do timing measurements under `systemctl start robot`, not from a shell.
4. **The kernel is PREEMPT_RT with `sched_rt_runtime_us=950000`.** Latency should be genuinely good, and a runaway RT thread is throttled at 95 %.
5. **No CPU isolation.** No `isolcpus`, and ~20 `limelight_*` services plus 4 vision servers plus Docker share the same 4 cores. Our loop is competing with the vision stack for CPU. `limelight_irqconf.service` exists, suggesting IRQ affinity *is* being managed, but nothing partitions cores for user code.
6. **Practical guidance stands unchanged from the roboRIO era, only more so:** keep the periodic methods short and allocation-light; use `addPeriodic(callback, period, offset)` to stagger sub-loops rather than spawning threads; if you truly need a high-rate control loop, prefer a `Notifier` (which rides the priority-40 HAL thread's alarm) over a hand-rolled `Thread` + `Threads.setCurrentThreadPriority`. Do not raise priority without measuring first.
7. **The design doc is a stub.** It documents *what WPILib does*, gives teams **no** guidance, and says nothing about ZGC, allocation, core pinning, or user threads. Do not over-read it.

`OpModeRobot.addPeriodic(callback, period[, offset])` is backed by a `PeriodicPriorityQueue` and a
single `NotifierJNI` alarm. **[SOURCE]**

---

## 7. Profiling and performance measurement

### 7.1 Inside WPILib

- **`org.wpilib.system.Watchdog`**: `OpModeRobot` records named epochs around the robot hooks and, since
  allwpilib b37455b13 (#9761), around the op mode's own `periodic()`. Overruns raise persistent alerts:
  `opmoderobot-loop-overrun` for the loop and `opmode-periodic-overrun` for the op mode
  (`OpModeRobot.java:562-572` at `afecc1194`). **[SOURCE]**
- **`org.wpilib.system.Tracer`**: manual epoch timing, rate-limited to one print per second. **[SOURCE]**
- **JMH** is a dependency of allwpilib itself (`benchmark` subproject). **[SOURCE]**

### 7.2 On-device JVM tooling

This is the good news, and it is a genuine upgrade over the roboRIO. **[VERIFIED-DEVICE]** the device
carries a **full JDK 25**, so:

- **JDK Flight Recorder** is present (`/bin/jfr`, and JFR is built into the JVM). This is the right tool for both loop timing and allocation profiling under ZGC. Options:
  - Attach live: `jcmd <pid> JFR.start name=robot settings=profile duration=60s filename=/tmp/robot.jfr`, then `jcmd <pid> JFR.dump`.
  - Or bake it into the launch by appending to `jvmArgs`:
    ```groovy
    deploy.targets.systemcore.artifacts.wpilibJava.jvmArgs.add(
      "-XX:StartFlightRecording=settings=profile,filename=/home/systemcore/robot.jfr,maxsize=100M")
    ```
    (`WPILibJavaArtifact.getJvmArgs()` returns a mutable `List<String>` — **[SOURCE]**.)
  - Pull the file back with `scp` and open in JDK Mission Control / `jfr print --events jdk.ObjectAllocationSample`.
- `jcmd <pid> GC.heap_info`, `jcmd <pid> Thread.print`, `jcmd <pid> VM.native_memory` (needs `-XX:NativeMemoryTracking`), `jstack`, `jmap -histo` all work.
- `jcmd -l` / `jps` will find the process because the robot runs as `systemcore` and we log in as `systemcore`. HotSpot perf data is on by default (GradleRIO adds `-XX:+UsePerfData` explicitly only in debug mode).
- **ZGC specifics:** JDK 25's `-XX:+UseZGC` is generational ZGC. Add `-Xlog:gc*:file=/home/systemcore/gc.log:time,uptime:filecount=3,filesize=10M` for a GC log; ZGC's stop-the-world pauses are sub-millisecond, so the failure mode to watch for is *allocation stall* (the mutator being throttled), not pause time. JFR's `jdk.ZAllocationStall` event is the one that matters. **[INFERRED]**
- **What is missing:** no `perf`, no async-profiler, no bpftrace. So no kernel-level or mixed-mode flame graphs out of the box. `strace` and `htop` are present. **[VERIFIED-DEVICE]**
- Also on-device: `top -H -p <pid>` to see per-thread CPU and confirm the RT threads are behaving; `chrt -p <tid>` to read a thread's actual scheduling policy and priority — that is the direct way to verify the priority-50/40 claims empirically once code is deployed.

## 8. Desktop simulation

`build.gradle` applies the `application` plugin and calls `wpi.java.configureApplication(application)`,
so the sim is the standard **`./gradlew run`** task; the alpha-6 `simulateJava` /
`configureExecutableTasks` generation is gone. `wpi.sim.addGui()` and `wpi.sim.addDriverstation()`
select the HAL sim extensions, and GradleRIO adds the same `--add-opens` / `--enable-native-access`
flags as the on-device launch. A hand-rolled `JavaExec` or IDE run configuration does not get them.
**[SOURCE]**

Desktop sim ran under WSLg with no X server setup. **[VERIFIED-LOCAL]** The sim binds NT on 5810 and
mDNS-announces as `robot`, like the device. **[INFERRED]** a name collision on one LAN is plausible.

---

## 9. Open questions

1. **Is GradleRIO 2027 configuration-cache compatible?** Untested.
2. **mDNS collision between the sim and the device.** Both announce as `robot` on 5810. Untested.
3. **What the dashboard's gunicorn API on :9001 exposes.** Not enumerated.
4. **Does the DS-based deploy location work with the 2027 Driver Station on Linux?**
   `FirstDsDeployLocation` exists; untested.

---

## 10. Key takeaways for this project

1. **Deploy is SSH.** Stop the systemd unit, SFTP jars/`.so`s/`robotCommand`/deploy files under
   `/home/systemcore`, enable and start the unit, `sync`.
2. **Supervision is `robot.service`**: `Restart=always`, `RestartSec=3`, `LimitRTPRIO=50`,
   `TimeoutStopSec=1`, gated on `/home/systemcore/robotCommand`. The console is the journal.
3. **The year gate is GradleRIO's, not WPILib's.** GradleRIO alpha-8 expects `2027_alpha7`; do not
   re-import `CommandsV3.json` from allwpilib main.
4. **ZGC is the default for deployed code.** A one-line override if measurement says otherwise.
5. **Only the CAN (50) and Notifier (40) HAL threads are real-time**, via `SCHED_RR`. User code is not.
   `Threads.setCurrentThreadPriority` is `@Deprecated` and capped at 50 by systemd.
6. **Profiling is far better than the roboRIO**: a full JDK 25 with JFR, `jcmd`, `jmap`, `jstack` on the
   device. No `perf`/async-profiler.
7. **The device is a Pi 5 running LimelightOS with PREEMPT_RT** and about 25 other services sharing 4
   cores with no CPU isolation.

---

## Appendix: source index

| Source | Used for |
|---|---|
| `~/dev/allwpilib` `MavenArtifacts.md`, `DevelopmentBuilds.md`, `README.md` | namespace, dev/local builds |
| `~/dev/allwpilib/design-docs/real-time-thread-priorities.md` | the RT table |
| `~/dev/allwpilib/hal/src/main/native/systemcore/{CAN,Notifier,Threads}.cpp` | priorities 50/40, `SCHED_RR` |
| `~/dev/allwpilib/wpilibj/.../framework/OpModeRobot.java` | loop structure, watchdogs, alerts |
| `~/dev/allwpilib/developerRobot/` | source-tree deploy, `-XX:+UseG1GC` |
| `wpilibsuite/GradleRIO` `deploy/systemcore/*`, `wpi/**` | `SystemCore`, `WPILibJavaArtifact`, `RobotCommandArtifact`, `GarbageCollectorType`, `WPIMavenExtension`, `WPIJavaDepsExtension` |
| `wpilibsuite/vscode-wpilib` `resources/gradle/{java,shared}/**` | the project template |
| `wpilibsuite/SystemcoreTesting/README.md` | addresses, packages |
| `GradleRIO-2027.0.0-alpha-8.jar`, `native-utils-2027.14.3.jar` (`javap`) | year gate, ZGC default |
| Live device, `ssh systemcore@192.168.1.202` | §2, §4, §6 (read-only) |
