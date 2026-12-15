"""Top-down plot of a run over the collision model's footprint. Needs Pillow.

+X is right (toward the blue wall), +Y up, origin at the field's centre: the WPILib field frame.
"""

import json
import math
from dataclasses import dataclass, field

import vision
from PIL import Image, ImageDraw

TRUE = (40, 170, 40)
ODOMETRY = (230, 140, 0)
ESTIMATE = (40, 90, 230)
ACCEPTED = (0, 0, 0)
REJECTED = (220, 0, 0)
RESIDUAL = (120, 120, 120)
FIELD = (200, 200, 200)
BACKGROUND = (255, 255, 255)

LENGTH, WIDTH = 16.541, 8.0692
SCALE = 60
MARGIN = 20
LEGEND = 40

TRACKS = (
    (vision.TRUE_POSE, TRUE, "true pose"),
    (vision.ODOMETRY_ONLY_POSE, ODOMETRY, "odometry only"),
    (vision.ESTIMATED_POSE, ESTIMATE, "estimate"),
)


@dataclass
class Plot:
    measurements: dict = field(default_factory=lambda: {"accepted": 0, "rejected": 0})
    unavailable: list = field(default_factory=list)

    @staticmethod
    def pixel(x, y):
        return MARGIN + (x + LENGTH / 2) * SCALE, LEGEND + MARGIN + (WIDTH / 2 - y) * SCALE


def plot(log, out, collision_model, start=0.0, end=math.inf, cameras=None):
    """Draws the poses and every camera's measurements between `start` and `end` log seconds."""
    result = Plot()
    image = Image.new(
        "RGB",
        (round(LENGTH * SCALE) + 2 * MARGIN, round(WIDTH * SCALE) + 2 * MARGIN + LEGEND),
        BACKGROUND,
    )
    draw = ImageDraw.Draw(image)
    px = result.pixel

    with open(collision_model) as f:
        for shape in json.load(f)["shapes"]:
            if shape["source"] != "floor":
                draw.polygon([px(*p) for p in _hull(_footprint(shape))], fill=FIELD)

    def window(name):
        return [(t, p) for t, p in log.samples(name) if start <= t <= end]

    for name, colour, _ in TRACKS:
        points = [px(p[0], p[1]) for _, p in window(name)]
        if not log.samples(name):
            result.unavailable.append(name)
        elif len(points) > 1:
            draw.line(points, fill=colour, width=3)

    measurements = [
        m
        for camera in cameras or log.cameras
        for m in log.measurements(camera)
        if start <= m.seconds <= end
    ]
    for m in measurements:
        estimate = log.at(vision.ESTIMATED_POSE, m.capture_seconds)
        if estimate:
            draw.line([px(*m.pose[:2]), px(*estimate[:2])], fill=RESIDUAL, width=1)
    for m in measurements:
        x, y = px(*m.pose[:2])
        if m.accepted:
            draw.ellipse([x - 4, y - 4, x + 4, y + 4], fill=ACCEPTED)
        else:
            draw.line([x - 5, y - 5, x + 5, y + 5], fill=REJECTED, width=2)
            draw.line([x - 5, y + 5, x + 5, y - 5], fill=REJECTED, width=2)
        result.measurements["accepted" if m.accepted else "rejected"] += 1

    legend = [(label, colour) for name, colour, label in TRACKS if name not in result.unavailable]
    legend += [("accepted (dot)", ACCEPTED), ("rejected (x)", REJECTED), ("residual", RESIDUAL)]
    x = MARGIN
    for label, colour in legend:
        draw.text((x, MARGIN // 2), label, fill=colour)
        x += 8 * len(label) + 20
    if result.unavailable:
        draw.text(
            (MARGIN, MARGIN // 2 + 14), "unavailable: " + ", ".join(result.unavailable), fill=0
        )

    image.save(out)
    return result


def _footprint(shape):
    if shape["type"] == "convex_hull":
        return [(v[0], v[1]) for v in shape["vertices"]]
    if shape["type"] == "box":
        hx, hy, hz = (s / 2 for s in shape["size"])
        local = [(a, b, c) for a in (-hx, hx) for b in (-hy, hy) for c in (-hz, hz)]
    else:
        r, h = shape["radius"], shape["length"] / 2
        rim = [(r * math.cos(a), r * math.sin(a)) for a in (i * math.pi / 12 for i in range(24))]
        local = [(a, b, c) for a, b in rim for c in (-h, h)]
    w, qx, qy, qz = shape["quaternion_wxyz"]
    cx, cy, _ = shape["position"]
    return [(cx + dx, cy + dy) for dx, dy in (_rotate(p, w, qx, qy, qz) for p in local)]


def _rotate(p, w, x, y, z):
    px, py, pz = p
    return (
        (1 - 2 * (y * y + z * z)) * px + 2 * (x * y - w * z) * py + 2 * (x * z + w * y) * pz,
        2 * (x * y + w * z) * px + (1 - 2 * (x * x + z * z)) * py + 2 * (y * z - w * x) * pz,
    )


def _hull(points):
    points = sorted(set(points))
    if len(points) < 3:
        return points

    def half(seq):
        out = []
        for p in seq:
            while len(out) > 1 and _cross(out[-2], out[-1], p) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]

    return half(points) + half(reversed(points))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
