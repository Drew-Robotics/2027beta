"""The vision signals of a WPILOG, decoded, with no dependencies.

Times are seconds from the log's first record. Poses are `Pose3d` struct order: x, y, z, qw, qx,
qy, qz. The signal paths here are the ones `Vision`, `VisionSim`, `PoseEstimator` and `Drive`
write; test_signal_names checks them against the Java.
"""

import bisect
import math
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
NO_HEADING_HISTORY = "NoHeadingHistory"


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

    def pose_at(self, name, seconds):
        """A pose signal between its samples, as WPILib's TimeInterpolatableBuffer gives it."""
        s = self.samples(name)
        i = bisect.bisect_right(s, seconds, key=lambda x: x[0])
        if i == 0:
            return s[0][1] if s else None
        if i == len(s) or s[i - 1][0] == seconds:
            return s[i - 1][1]
        (t0, a), (t1, b) = s[i - 1], s[i]
        return interpolate_pose(a, b, (seconds - t0) / (t1 - t0))

    def _sample_at(self, name, seconds):
        s = self.samples(name)
        i = bisect.bisect_right(s, seconds, key=lambda x: x[0])
        return s[i - 1] if i else None

    def measurements(self, camera):
        cam = CAMERAS + camera + "/"
        # One sample each per verdict. Measurement and Timestamp are one per verdict that had a
        # pose, which a NoHeadingHistory rejection does not.
        verdicts = zip(*(self.samples(cam + n) for n in ("StdDevs", "Accepted", "Reason")))
        posed = zip(*(self.samples(cam + n) for n in ("Measurement", "Timestamp")))
        start = self.start_nanos / 1e9
        return [
            Measurement(m[0], m[1], t[1] - start, list(s[1]), a[1], r[1])
            for s, a, r in verdicts
            if r[1] != NO_HEADING_HISTORY
            for m, t in [next(posed)]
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


def interpolate_pose(a, b, t):
    """Pose3d.interpolate: along the twist from a to b, so a turn while moving follows an arc."""
    qa, qb = a[3:], b[3:]
    relative = _q_mul(_q_conj(qa), qb)
    offset = _rotate(_q_conj(qa), [b[i] - a[i] for i in range(3)])
    w = _rotation_vector(relative)
    u = _solve(_v_matrix(w), offset)
    w_t = [t * c for c in w]
    step = _matvec(_v_matrix(w_t), [t * c for c in u])
    position = [a[i] + c for i, c in enumerate(_rotate(qa, step))]
    return tuple(position) + _q_mul(qa, _quaternion(w_t))


def _q_mul(p, q):
    w1, x1, y1, z1 = p
    w2, x2, y2, z2 = q
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def _q_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def _rotate(q, v):
    return list(_q_mul(_q_mul(q, (0.0, *v)), _q_conj(q))[1:])


def _rotation_vector(q):
    w, x, y, z = q if q[0] >= 0 else tuple(-c for c in q)
    sin_half = math.sqrt(x * x + y * y + z * z)
    if sin_half < 1e-12:
        return [2 * x, 2 * y, 2 * z]
    scale = 2 * math.atan2(sin_half, w) / sin_half
    return [scale * x, scale * y, scale * z]


def _quaternion(w):
    theta = math.sqrt(sum(c * c for c in w))
    if theta < 1e-12:
        return (1.0, w[0] / 2, w[1] / 2, w[2] / 2)
    k = math.sin(theta / 2) / theta
    return (math.cos(theta / 2), k * w[0], k * w[1], k * w[2])


# The SE(3) exponential's left Jacobian: a twist's translation is this times its linear part.
def _v_matrix(w):
    theta_sq = sum(c * c for c in w)
    if theta_sq < 1e-18:
        a, b = 0.5, 1 / 6
    else:
        theta = math.sqrt(theta_sq)
        a = (1 - math.cos(theta)) / theta_sq
        b = (theta - math.sin(theta)) / (theta_sq * theta)
    x, y, z = w
    k = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
    k2 = [[sum(k[i][n] * k[n][j] for n in range(3)) for j in range(3)] for i in range(3)]
    return [[(i == j) + a * k[i][j] + b * k2[i][j] for j in range(3)] for i in range(3)]


def _matvec(m, v):
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def _solve(m, v):
    def det(a):
        return (
            a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
        )

    d = det(m)
    columns = []
    for c in range(3):
        replaced = [[v[i] if j == c else m[i][j] for j in range(3)] for i in range(3)]
        columns.append(det(replaced) / d)
    return columns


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
