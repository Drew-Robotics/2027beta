"""Known robot problems, looked for in WPILOGs. No dependencies.

    python3 -I .claude/skills/analyze-match/checks.py <log or folder>...

A result is `finding`, `clear` or `unavailable`. A signal the log does not carry makes its check
`unavailable`, never `clear`. Times are seconds from the log's first record.
"""

import bisect
import fnmatch
import mmap
import os
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from datalog import DataLogReader  # noqa: E402

CONTROL_WORD = "DS:controlWord"
TRUE_POSE = "/Telemetry/Sim/TruePose"
ROBOT = "/Telemetry/Robot/"
CAN = ROBOT + "Can/Bus0/"
DRIVE = "/Telemetry/Drive/"
CORNERS = ("FrontLeft", "FrontRight", "BackLeft", "BackRight")
CAMERAS = "/Telemetry/Vision/Cameras/"

# Limits marked [guess] have not been checked against a robot log.
MIN_BATTERY_VOLTS = 7.0  # [guess]
MAX_LOOP_SECONDS = 0.015  # [guess] three 5 ms periods
CAN_ERROR_WARNING = 96  # the CAN specification's error-warning level
MAX_MOTOR_KELVIN = 353.15  # [guess] 80 °C
MAX_SLIP_SHARE = 0.10  # [guess]
MAX_REJECTED_SHARE = 0.50  # [guess]
MIN_FRAMES = 20
MAX_CROSS_TRACK_METRES = 0.30  # [guess]


@dataclass
class Finding:
    signal: str
    seconds: float
    value: object
    limit: object
    detail: str
    # How far past its limit, to order findings of one check. Not comparable between checks.
    excess: float = 1.0


@dataclass
class Result:
    check: str
    findings: list = field(default_factory=list)
    missing: list = field(default_factory=list)

    @property
    def status(self):
        if self.findings:
            return "finding"
        return "unavailable" if self.missing else "clear"


def modules(*leaves):
    return [f"{DRIVE}Modules/{corner}/{leaf}" for corner in CORNERS for leaf in leaves]


class Log:
    def __init__(self, path, wanted):
        self.signals = {}
        names, keep, start, end = {}, {}, None, 0
        self.is_sim = False
        with open(path, "rb") as f:
            if os.path.getsize(path) == 0:
                raise ValueError("empty file")
            reader = DataLogReader(mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ))
            if not reader:
                raise ValueError("not a WPILOG")
            for record in reader:
                if record.isStart():
                    data = record.getStartData()
                    names[data.entry] = data.name
                    self.is_sim |= data.name == TRUE_POSE
                    keep[data.entry] = (
                        _decoder(data.type)
                        if any(fnmatch.fnmatchcase(data.name, w) for w in wanted)
                        else None
                    )
                    continue
                if record.isControl():
                    continue
                if start is None:
                    start = record.timestamp
                end = max(end, record.timestamp)
                decode = keep.get(record.entry)
                if decode:
                    self.signals.setdefault(names[record.entry], []).append(
                        ((record.timestamp - start) / 1e9, decode(record))
                    )
        for samples in self.signals.values():
            samples.sort(key=lambda s: s[0])
        self.seconds = (end - (start or 0)) / 1e9
        self.enabled = self._enabled_windows()

    def _enabled_windows(self):
        windows, since = [], None
        for seconds, word in self.signals.get(CONTROL_WORD, []):
            on = bool(word >> 58 & 1)
            if on and since is None:
                since = seconds
            elif not on and since is not None:
                windows.append((since, seconds))
                since = None
        if since is not None:
            windows.append((since, self.seconds))
        return windows

    def matching(self, pattern):
        return sorted(n for n in self.signals if fnmatch.fnmatchcase(n, pattern))

    def while_enabled(self, name):
        """The samples written while enabled, and the value held at each enable."""
        samples = self.signals[name]
        out = []
        for start, end in self.enabled:
            first = bisect.bisect_right(samples, start, key=lambda s: s[0])
            last = bisect.bisect_right(samples, end, key=lambda s: s[0])
            if first:
                out.append((start, samples[first - 1][1]))
            out += samples[first:last]
        return out

    def written_while_enabled(self, name):
        return [s for s in self.signals[name] if any(a < s[0] <= b for a, b in self.enabled)]


def _decoder(type_):
    return {
        "boolean": lambda r: r.getBoolean(),
        "double": lambda r: r.getDouble(),
        "int64": lambda r: r.getInteger(),
        "string": lambda r: r.getString(),
        "boolean[]": lambda r: r.getBooleanArray(),
        "struct:ControlWord": lambda r: r.getInteger() & (1 << 64) - 1,
    }.get(type_)


def _past(name, samples, limit, detail, bad, worse=max):
    """One finding, at the worst of the samples that are bad."""
    over = [s for s in samples if bad(s[1])]
    if not over:
        return []
    seconds, value = worse(over, key=lambda s: s[1])
    excess = abs(value / limit) if limit else float(value)
    return [Finding(name, seconds, value, limit, f"{detail}, {len(over)} samples", excess)]


def _first_true(name, samples, detail):
    seconds = next((s for s, value in samples if value), None)
    return [] if seconds is None else [Finding(name, seconds, True, False, detail)]


def _increases(name, samples, detail):
    ups = [(b[0], b[1] - a[1]) for a, b in zip(samples, samples[1:]) if b[1] > a[1]]
    if not ups:
        return []
    total = sum(up for _, up in ups)
    return [Finding(name, ups[0][0], total, 0, f"{detail}, up by {total}", total)]


# Powering off sags the battery, so both voltage checks look only at the enabled robot.
def brownout(log, name):
    return _first_true(name, log.while_enabled(name), "the robot browned out")


def low_battery(log, name):
    low = log.while_enabled(name)
    found = _past(name, low, MIN_BATTERY_VOLTS, "V", lambda v: v < MIN_BATTERY_VOLTS, min)
    for f in found:
        f.excess = MIN_BATTERY_VOLTS / max(f.value, 0.1)
    return found


def slow_loops(log, name):
    samples = log.written_while_enabled(name)
    return _past(name, samples, MAX_LOOP_SECONDS, "s", lambda v: v > MAX_LOOP_SECONDS)


def can_errors(log, name):
    samples = log.signals[name]
    if name.endswith(("BusOff", "TxFull")):
        return _increases(name, samples, "count")
    return _past(
        name, samples, CAN_ERROR_WARNING, "error counter", lambda v: v >= CAN_ERROR_WARNING
    )


def module_faults(log, name):
    raised = [(s, v) for s, v in log.signals[name] if v]
    if not raised:
        return []
    bits = 0
    for _, v in raised:
        bits |= v
    detail = f"rawBits {bits:#x}; REVLib's Faults and Warnings name the bits"
    return [Finding(name, raised[0][0], bits, 0, detail, bits.bit_count())]


# Reseeding is routine while disabled. Enabled, it only follows a SPARK reset.
def steer_controller_reset(log, name):
    found = []
    for window in log.enabled:
        inside = [s for s in log.while_enabled(name) if window[0] <= s[0] <= window[1]]
        found += _increases(name, inside, "steer reseeds while enabled")
    return found


def ambiguous_steer_angle(log, name):
    return _first_true(name, log.while_enabled(name), "the steer angle may be about 10° off")


def hot_motors(log, name):
    samples = log.signals[name]
    return _past(name, samples, MAX_MOTOR_KELVIN, "K", lambda v: v > MAX_MOTOR_KELVIN)


def wheel_slip(log, name):
    samples = log.while_enabled(name)
    slipping, longest = 0.0, (0.0, 0.0)
    for start, end in log.enabled:
        inside = [s for s in samples if start <= s[0] <= end]
        since = None
        for seconds, flags in inside + [(end, [])]:
            if any(flags) and since is None:
                since = seconds
            elif not any(flags) and since is not None:
                slipping += seconds - since
                longest = max(longest, (seconds - since, since), key=lambda x: x[0])
                since = None
    share = slipping / sum(end - start for start, end in log.enabled)
    if share <= MAX_SLIP_SHARE:
        return []
    detail = f"slipping for {share:.0%} of the enabled time; the longest slip is {longest[0]:.2f} s"
    return [Finding(name, longest[1], share, MAX_SLIP_SHARE, detail, share / MAX_SLIP_SHARE)]


def rejected_vision(log, name):
    verdicts = log.written_while_enabled(name)
    rejected = [s for s, accepted in verdicts if not accepted]
    if len(verdicts) < MIN_FRAMES or len(rejected) <= MAX_REJECTED_SHARE * len(verdicts):
        return []
    share = len(rejected) / len(verdicts)
    # Accepted and Reason are logged in the same call, so they share a stamp.
    at = set(rejected)
    given = log.signals.get(name.removesuffix("Accepted") + "Reason", [])
    reasons = Counter(r for s, r in given if s in at).most_common(2)
    why = ", ".join(f"{r} {n}" for r, n in reasons) or "no Reason logged"
    detail = f"rejected {len(rejected)} of {len(verdicts)} frames: {why}"
    return [
        Finding(name, rejected[0], share, MAX_REJECTED_SHARE, detail, share / MAX_REJECTED_SHARE)
    ]


def path_error(log, name):
    samples = log.signals[name]
    if name.endswith("TimedOut"):
        return _first_true(name, samples, "ended by its timeout")
    limit = MAX_CROSS_TRACK_METRES
    return _past(name, [(s, abs(v)) for s, v in samples], limit, "m", lambda v: v > limit)


@dataclass
class Check:
    name: str
    # Each must be in the log, as one signal per name or at least one per pattern.
    signals: list
    find: object
    needs_enable: bool = False
    in_sim: bool = True


FAULT_WORDS = ("DriveFaults", "SteerFaults", "SteerStickyWarnings")

# Worst first: this order ranks the findings of a report.
CHECKS = [
    Check("brownout", [ROBOT + "BrownedOut"], brownout, needs_enable=True, in_sim=False),
    Check(
        "CAN errors",
        [CAN + n for n in ("BusOff", "TxFull", "ReceiveErrors", "TransmitErrors")],
        can_errors,
        in_sim=False,
    ),
    Check(
        "steer controller reset",
        modules("SteerSeeds"),
        steer_controller_reset,
        needs_enable=True,
        in_sim=False,
    ),
    Check("module faults", modules(*FAULT_WORDS), module_faults, in_sim=False),
    Check(
        "ambiguous steer angle",
        modules("SteerSeedAmbiguous"),
        ambiguous_steer_angle,
        needs_enable=True,
    ),
    Check("low battery", [ROBOT + "BatteryVoltage"], low_battery, needs_enable=True),
    Check("hot motors", modules("DriveTemp", "SteerTemp"), hot_motors, in_sim=False),
    Check("slow loops", [ROBOT + "LoopDelta"], slow_loops, needs_enable=True),
    Check(
        "path following",
        [DRIVE + "Following/TimedOut", DRIVE + "Following/CrossTrackError"],
        path_error,
    ),
    Check("drive to pose", [DRIVE + "DriveToPose/TimedOut"], path_error),
    Check("rejected vision", [CAMERAS + "*/Accepted"], rejected_vision, needs_enable=True),
    Check("wheel slip", [DRIVE + "Odometry/ModuleSlipDetected"], wheel_slip, needs_enable=True),
]

WANTED = [CONTROL_WORD, CAMERAS + "*/Reason"] + [s for c in CHECKS for s in c.signals]


def _run(check, log):
    result = Result(check.name)
    if log.is_sim and not check.in_sim:
        result.missing.append("the simulation does not model it")
        return result
    if check.needs_enable and not log.enabled:
        why = "never enabled" if CONTROL_WORD in log.signals else CONTROL_WORD
        result.missing.append(why)
        return result
    for pattern in check.signals:
        names = log.matching(pattern)
        if not names:
            result.missing.append(pattern)
        for name in names:
            result.findings += check.find(log, name)
    result.findings.sort(key=lambda f: -f.excess)
    return result


def run(path):
    log = Log(path, WANTED)
    return [_run(check, log) for check in CHECKS]


def _logs(arguments):
    for argument in map(Path, arguments):
        yield from sorted(argument.rglob("*.wpilog")) if argument.is_dir() else [argument]


def _show(value):
    return f"{value:.4g}" if isinstance(value, float) else str(value)


def report(paths):
    found, quiet, unreadable = [], [], []
    for path in paths:
        try:
            results = run(path)
        except (OSError, ValueError) as error:
            unreadable.append(f"{path}: unreadable: {error}")
            continue
        for rank, result in enumerate(results):
            if result.findings:
                found.append((rank, -result.findings[0].excess, path, result))
        clear = [r.check for r in results if r.status == "clear"]
        absent = [f"{r.check} ({_missing(r)})" for r in results if r.missing]
        quiet.append(
            f"{path}\n  clear: {', '.join(clear) or 'none'}"
            f"\n  unavailable: {'; '.join(absent) or 'none'}"
        )
    found.sort(key=lambda x: x[:2])
    lines = [f"{len(found)} findings, worst first"]
    for _, _, path, result in found:
        f = result.findings[0]
        lines.append(f"{result.check}: {f.signal} at {f.seconds:.3f} s in {path}")
        lines.append(f"  {_show(f.value)} against {_show(f.limit)}: {f.detail}")
        if others := [f"{o.signal} at {o.seconds:.3f} s" for o in result.findings[1:]]:
            lines.append(f"  also {'; '.join(others)}")
    return "\n".join(lines + [""] + unreadable + quiet)


def _missing(result):
    more = len(result.missing) - 1
    return result.missing[0] + (f" and {more} more" if more else "")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    print(report(_logs(sys.argv[1:])))
