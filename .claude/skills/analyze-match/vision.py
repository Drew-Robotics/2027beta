"""The vision signals of a WPILOG, decoded, with no dependencies.

Times are seconds from the log's first record. Poses are `Pose3d` struct order: x, y, z, qw, qx,
qy, qz. The signal paths here are the ones `Vision`, `VisionSim`, `PoseEstimator` and `Drive`
write; test_signal_names checks them against the Java.
"""

import bisect
import mmap
import struct
from dataclasses import dataclass

import photon_result
from datalog import DataLogReader

TRUE_POSE = "/Telemetry/Sim/TruePose"
ESTIMATED_POSE = "/Telemetry/Drive/Odometry/EstimatedPose"
ODOMETRY_ONLY_POSE = "/Telemetry/Drive/Odometry/OdometryOnlyPose"
CAMERAS = "/Telemetry/Vision/Cameras/"
SIM_VISION = "/Telemetry/Sim/Vision/"

_SEVEN_DOUBLES = struct.Struct("<7d")
_RESULT = "proto:photonvision.proto.ProtobufPhotonPipelineResult"


@dataclass
class Measurement:
    seconds: float
    pose: tuple
    # Log time, like `seconds`; the logged Timestamp is the robot clock's.
    capture_seconds: float
    std_devs: list
    accepted: bool
    reason: str


class VisionLog:
    def __init__(self, signals, start_nanos):
        self._signals = signals
        self.start_nanos = start_nanos

    @classmethod
    def read(cls, path):
        with open(path, "rb") as f:
            buf = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
            entries, signals, start = {}, {}, None
            for record in DataLogReader(buf):
                if record.isStart():
                    data = record.getStartData()
                    entries[data.entry] = data
                    continue
                if record.isControl():
                    continue
                if start is None:
                    start = record.timestamp
                entry = entries[record.entry]
                value = _decode(entry.type, record)
                if value is not None:
                    signals.setdefault(entry.name, []).append(
                        ((record.timestamp - start) / 1e9, value)
                    )
        return cls(signals, start or 0)

    @property
    def is_sim(self):
        return TRUE_POSE in self._signals

    @property
    def cameras(self):
        return sorted(
            {n[len(CAMERAS) :].split("/")[0] for n in self._signals if n.startswith(CAMERAS)}
        )

    def names(self):
        return sorted(self._signals)

    def samples(self, name):
        return self._signals.get(name, [])

    # Signals are written on change, so the last sample at or before the time holds.
    def at(self, name, seconds):
        sample = self._sample_at(name, seconds)
        return sample[1] if sample else None

    def _sample_at(self, name, seconds):
        s = self.samples(name)
        i = bisect.bisect_right(s, seconds, key=lambda x: x[0])
        return s[i - 1] if i else None

    def measurements(self, camera):
        cam = CAMERAS + camera + "/"
        # Written together, one sample each per measurement.
        columns = [self.samples(cam + n) for n in ("Measurement", "Timestamp", "StdDevs")]
        verdicts = [self.samples(cam + n) for n in ("Accepted", "Reason")]
        start = self.start_nanos / 1e9
        return [
            Measurement(m[0], m[1], t[1] - start, list(s[1]), a[1], r[1])
            for m, t, s, a, r in zip(*columns, *verdicts)
        ]

    # The sim's own record of a frame: visible ids, and hidden id -> the part that hid it.
    def sighting(self, camera, seconds):
        base = SIM_VISION + camera + "/"
        visible = self._sample_at(base + "VisibleTags", seconds)
        if visible is None:
            return None
        hidden = self.at(base + "HiddenTags", visible[0]) or []
        by = self.at(base + "HiddenBy", visible[0]) or []
        return list(visible[1]), dict(zip(hidden, by))

    def frame(self, camera, seconds):
        """The last result logged at or before `seconds`, with its log time."""
        return self._sample_at(CAMERAS + camera + "/Result", seconds)

    def why_not_seen(self, camera, tag, seconds):
        frame = self.frame(camera, seconds)
        if frame is None:
            return f"unavailable: no {CAMERAS}{camera}/Result at or before {seconds:.3f} s"
        logged, result = frame
        ids = [t.fiducial_id for t in result.targets]
        if tag in ids:
            return f"reported: tag {tag} is in the frame logged at {logged:.3f} s ({ids})"
        # The sim logs a frame's sighting the loop before the result is read.
        sighting = self.sighting(camera, logged)
        if sighting is None:
            return (
                f"unavailable: tag {tag} is not in the frame logged at {logged:.3f} s ({ids}), "
                f"and this log has no {SIM_VISION}{camera} to say why"
            )
        visible, hidden = sighting
        if tag in hidden:
            return f"hidden by {hidden[tag]}: the sim's ray to a corner of tag {tag} hit it"
        if tag in visible:
            return (
                f"dropped by PhotonLib: the sim saw tag {tag} but the frame at {logged:.3f} s "
                f"lacks it. A corner left the image after noise, or it was under the minimum area"
            )
        return (
            f"out of view: the sim had tag {tag} neither visible nor hidden, so it was outside the "
            f"field of view, facing away, or too far. Render the view to tell which"
        )


def _decode(type_, record):
    if type_ in ("struct:Pose3d", "struct:Transform3d"):
        return _SEVEN_DOUBLES.unpack(bytes(record.data))
    if type_ == _RESULT:
        return photon_result.decode(record.data)
    decoders = {
        "boolean": record.getBoolean,
        "double": record.getDouble,
        "int64": record.getInteger,
        "string": record.getString,
        "double[]": lambda: list(record.getDoubleArray()),
        "int64[]": lambda: list(record.getIntegerArray()),
        "string[]": record.getStringArray,
    }
    decode = decoders.get(type_)
    return decode() if decode else None
