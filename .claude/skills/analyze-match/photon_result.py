"""Decodes `proto:photonvision.proto.ProtobufPhotonPipelineResult` records, with no dependencies.

Field numbers are hard-coded from photon-targeting/src/main/proto/photon.proto (PhotonVision
aa1e0778) and wpi/math/protobuf/geometry3d.proto (allwpilib afecc1194). proto3 omits a field that
is zero, so every field defaults to zero or empty. Transforms come back as `Pose3d` struct order:
x, y, z, qw, qx, qy, qz.
"""

import struct
from dataclasses import dataclass, field


@dataclass
class Target:
    fiducial_id: int = 0
    yaw: float = 0.0
    pitch: float = 0.0
    area: float = 0.0
    skew: float = 0.0
    pose_ambiguity: float = 0.0
    best_camera_to_target: tuple = None
    alt_camera_to_target: tuple = None
    detected_corners: list = field(default_factory=list)
    min_area_rect_corners: list = field(default_factory=list)


@dataclass
class Result:
    targets: list = field(default_factory=list)
    sequence_id: int = 0
    # The robot's monotonic clock, the same base as a WPILOG record's timestamp.
    capture_timestamp_nanos: int = 0
    nt_publish_timestamp_nanos: int = 0
    multi_tag_field_to_camera: tuple = None
    multi_tag_reprojection_error: float = 0.0
    multi_tag_ids: list = field(default_factory=list)


def decode(data):
    out = Result()
    for f, wire, v in _fields(bytes(data)):
        if f == 2:
            out.targets.append(_target(v))
        elif f == 3:
            _multi_tag(v, out)
        elif f == 4:
            out.sequence_id = _signed(v)
        elif f == 5:
            out.capture_timestamp_nanos = _signed(v)
        elif f == 6:
            out.nt_publish_timestamp_nanos = _signed(v)
    return out


def _target(b):
    t = Target()
    doubles = {1: "yaw", 2: "pitch", 3: "area", 4: "skew", 8: "pose_ambiguity"}
    for f, _, v in _fields(b):
        if f in doubles:
            setattr(t, doubles[f], _double(v))
        elif f == 5:
            t.fiducial_id = _signed(v)
        elif f == 6:
            t.best_camera_to_target = _transform3d(v)
        elif f == 7:
            t.alt_camera_to_target = _transform3d(v)
        elif f == 9:
            t.min_area_rect_corners.append(_doubles(v, 2))
        elif f == 10:
            t.detected_corners.append(_doubles(v, 2))
    return t


def _multi_tag(b, out):
    for f, wire, v in _fields(b):
        if f == 1:
            for g, _, w in _fields(v):
                if g == 2:
                    out.multi_tag_field_to_camera = _transform3d(w)
                elif g == 3:
                    out.multi_tag_reprojection_error = _double(w)
        elif f == 2 and wire == 2:
            i = 0
            while i < len(v):
                x, i = _varint(v, i)
                out.multi_tag_ids.append(_signed(x))
        elif f == 2:
            out.multi_tag_ids.append(_signed(v))


def _transform3d(b):
    translation, rotation = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)
    for f, _, v in _fields(b):
        if f == 1:
            translation = _doubles(v, 3)
        elif f == 2:
            for g, _, w in _fields(v):
                if g == 1:
                    rotation = _doubles(w, 4)
    return translation + rotation


def _doubles(b, n):
    out = [0.0] * n
    for f, _, v in _fields(b):
        out[f - 1] = _double(v)
    return tuple(out)


def _fields(b):
    i = 0
    while i < len(b):
        key, i = _varint(b, i)
        f, wire = key >> 3, key & 7
        if wire == 0:
            v, i = _varint(b, i)
        elif wire == 1:
            v, i = b[i : i + 8], i + 8
        elif wire == 2:
            n, i = _varint(b, i)
            v, i = b[i : i + n], i + n
        elif wire == 5:
            v, i = b[i : i + 4], i + 4
        else:
            raise ValueError(f"wire type {wire}")
        yield f, wire, v


def _varint(b, i):
    v = shift = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << shift
        shift += 7
        if c < 0x80:
            return v, i


def _double(v):
    return struct.unpack("<d", v)[0]


# A negative int32 is sign-extended to a 10-byte varint.
def _signed(v):
    return v - (1 << 64) if v >= 1 << 63 else v
