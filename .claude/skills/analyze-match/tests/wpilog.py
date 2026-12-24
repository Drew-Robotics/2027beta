"""Writes small WPILOGs for the tests, in the format DataLog writes and datalog.py reads."""

import struct

POSE3D = struct.Struct("<7d")

SIM_VISION = "/Telemetry/Sim/Vision/"
CAMERAS = "/Telemetry/Vision/Cameras/"


class Writer:
    def __init__(self):
        self.out = bytearray(b"WPILOG" + struct.pack("<HI", 0x0100, 0))
        self.ids = {}
        # Time zero, as a real log's first systemTime is.
        self.write("systemTime", "int64", 0.0, struct.pack("<q", 0))

    # Seconds from the log's start; the file stores microseconds.
    def write(self, name, type_, seconds, payload):
        if name not in self.ids:
            self.ids[name] = len(self.ids) + 1
            start = bytearray([0]) + struct.pack("<I", self.ids[name])
            for s in (name, type_, ""):
                start += struct.pack("<I", len(s)) + s.encode()
            self._record(0, seconds, bytes(start))
        self._record(self.ids[name], seconds, payload)

    def _record(self, entry, seconds, payload):
        self.out += bytes([0x7F]) + struct.pack("<IIQ", entry, len(payload), round(seconds * 1e6))
        self.out += payload

    def pose(self, name, seconds, pose):
        self.write(name, "struct:Pose3d", seconds, POSE3D.pack(*pose))

    def transform(self, name, seconds, transform):
        self.write(name, "struct:Transform3d", seconds, POSE3D.pack(*transform))

    def boolean(self, name, seconds, value):
        self.write(name, "boolean", seconds, bytes([value]))

    def double(self, name, seconds, value):
        self.write(name, "double", seconds, struct.pack("<d", value))

    def string(self, name, seconds, value):
        self.write(name, "string", seconds, value.encode())

    def doubles(self, name, seconds, values):
        self.write(name, "double[]", seconds, struct.pack(f"<{len(values)}d", *values))

    def integer(self, name, seconds, value):
        self.write(name, "int64", seconds, struct.pack("<q", value))

    def booleans(self, name, seconds, values):
        self.write(name, "boolean[]", seconds, bytes(values))

    def enabled(self, seconds, value):
        word = struct.pack("<Q", int(value) << 58)
        self.write("DS:controlWord", "struct:ControlWord", seconds, word)

    def ints(self, name, seconds, values):
        self.write(name, "int64[]", seconds, struct.pack(f"<{len(values)}q", *values))

    def strings(self, name, seconds, values):
        payload = struct.pack("<I", len(values))
        for s in values:
            payload += struct.pack("<I", len(s)) + s.encode()
        self.write(name, "string[]", seconds, payload)

    def result(self, camera, seconds, ids, capture_seconds):
        targets = b"".join(_message(2, _varint_field(5, i)) for i in ids)
        frame = targets + _varint_field(5, round(capture_seconds * 1e9))
        self.write(
            CAMERAS + camera + "/Result",
            "proto:photonvision.proto.ProtobufPhotonPipelineResult",
            seconds,
            frame,
        )

    def sighting(self, camera, seconds, visible, hidden):
        self.ints(SIM_VISION + camera + "/VisibleTags", seconds, visible)
        self.ints(SIM_VISION + camera + "/HiddenTags", seconds, list(hidden))
        self.strings(SIM_VISION + camera + "/HiddenBy", seconds, list(hidden.values()))

    def save(self, path):
        with open(path, "wb") as f:
            f.write(self.out)
        return path


def _varint(v):
    out = bytearray()
    v &= (1 << 64) - 1
    while True:
        b, v = v & 0x7F, v >> 7
        out.append(b | (0x80 if v else 0))
        if not v:
            return bytes(out)


def _varint_field(f, v):
    return _varint(f << 3) + _varint(v)


def _message(f, body):
    return _varint(f << 3 | 2) + _varint(len(body)) + body
