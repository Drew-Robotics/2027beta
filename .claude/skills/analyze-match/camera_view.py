"""Renders what one camera saw at a time, from the log alone. Needs trimesh, numpy and Pillow.

A low-resolution depth image through the collision model, with every tag the camera faces
outlined: green when the rays to all four corners are clear, red when a part hides one. Pinhole,
no distortion. Camera +X is forward, +Y left, +Z up.
"""

import glob
import json
import math
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh
import vision
from PIL import Image, ImageDraw
from trimesh.transformations import quaternion_matrix

VISIBLE = (60, 255, 60)
HIDDEN = (255, 60, 60)
REPORTED = (255, 220, 0)

FAR = 10.0
ZOOM = 4
TAG_HALF_SIZE = 0.1651 / 2
# A ray that stops this far short of a corner has hit something in front of the tag.
OCCLUSION_MARGIN = 0.01
PLACEHOLDER = (1280, 800, 70.0)
LAYOUT_IN_JAR = "org/wpilib/fields/frc/2026-rebuilt-welded.json"
GRADLE_JARS = "~/.gradle/caches/modules-2/files-2.1/org.wpilib.fields/fields-java/*/*/*.jar"


@dataclass
class TagView:
    id: int
    status: str
    blockers: list = field(default_factory=list)
    reported: bool = False
    # What the sim logged for this frame: "visible", "hidden" or None when it logged nothing.
    logged: str = None


@dataclass
class View:
    camera_pose: tuple
    pose_source: str
    intrinsics_source: str
    width: int
    height: int
    depth: np.ndarray
    tags: dict
    capture_seconds: float
    notes: list = field(default_factory=list)
    _project: object = None

    def project(self, point):
        return self._project(np.asarray(point, float))

    # A tag the render and the sim's own sighting disagree about is a finding in itself.
    @property
    def disagreements(self):
        return [
            t
            for t in self.tags.values()
            if t.logged and t.status in ("visible", "hidden") and t.logged != t.status
        ]


def render(log, camera, seconds, out, collision_model, layout=None, width=160):
    """The last frame at or before `seconds`, from where the camera was when it was captured."""
    frame = log.frame(camera, seconds)
    capture = (frame[1].capture_timestamp_nanos - log.start_nanos) / 1e9 if frame else seconds
    pose, pose_source = camera_pose(log, camera, capture)
    full_width, full_height, intrinsics, intrinsics_source = _intrinsics(log, camera)
    scale = width / full_width
    height = round(full_height * scale)
    fx, fy, cx, cy = (
        intrinsics[0] * scale,
        intrinsics[1] * scale,
        (intrinsics[2] + 0.5) * scale - 0.5,
        (intrinsics[3] + 0.5) * scale - 0.5,
    )

    meshes, sources = _collision_meshes(collision_model)
    mesh = trimesh.util.concatenate(meshes)
    owner = np.concatenate([np.full(len(m.faces), i) for i, m in enumerate(meshes)])
    eye = np.array(pose[:3])
    rotation = quaternion_matrix(pose[3:])[:3, :3]

    u, v = np.meshgrid(np.arange(width), np.arange(height))
    rays = np.stack([np.ones(u.shape), -(u - cx) / fx, -(v - cy) / fy], -1).reshape(-1, 3)
    rays = rays @ rotation.T
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    hits, ray_index, _ = mesh.ray.intersects_location(
        np.repeat([eye], len(rays), 0), rays, multiple_hits=False
    )
    depth = np.full(len(rays), math.inf)
    depth[ray_index] = np.linalg.norm(hits - eye, axis=1)
    depth = depth.reshape(height, width)

    def project(p):
        c = rotation.T @ (p - eye)
        return cx - fx * c[1] / c[0], cy - fy * c[2] / c[0]

    reported = {}
    if frame:
        for t in frame[1].targets:
            reported[t.fiducial_id] = [
                ((x + 0.5) * scale - 0.5, (y + 0.5) * scale - 0.5) for x, y in t.detected_corners
            ]
    sighting = log.sighting(camera, frame[0]) if frame else None

    tags, outlines = {}, {}
    for tag in load_layout(layout):
        view = _sight(tag, eye, rotation, project, width, height, mesh, owner, sources)
        view.reported = view.id in reported
        if sighting:
            visible, hidden = sighting
            view.logged = (
                "visible" if view.id in visible else "hidden" if view.id in hidden else None
            )
        tags[view.id] = view
        if view.status in ("visible", "hidden"):
            outlines[view.id] = [project(c) for c in _corners(tag)]

    result = View(
        pose,
        pose_source,
        intrinsics_source,
        width,
        height,
        depth,
        tags,
        capture,
        _project=project,
    )
    if not frame:
        result.notes.append(f"no {vision.CAMERAS}{camera}/Result at or before {seconds:.3f} s")
    if not sighting:
        result.notes.append("the log has no sim sighting, so `logged` is unknown for every tag")
    _draw(result, out, outlines, reported, camera)
    return result


def camera_pose(log, camera, seconds):
    """The camera's pose: the true one in sim, else the estimate's idea of it."""
    true = log.pose_at(vision.SIM_VISION + camera + "/TruePose", seconds)
    if true:
        return true, "true"
    estimate = log.at(vision.ESTIMATED_POSE, seconds)
    robot_to_camera = log.at(vision.CAMERAS + camera + "/RobotToCamera", seconds)
    if not (estimate and robot_to_camera):
        raise LookupError(
            f"camera pose unavailable: no {vision.SIM_VISION}{camera}/TruePose, and no "
            f"{vision.ESTIMATED_POSE} with {vision.CAMERAS}{camera}/RobotToCamera"
        )
    return _compose(estimate, robot_to_camera), "estimate"


def load_layout(path=None):
    """The 2026 welded tags, from a layout JSON, a fields-java jar, or the Gradle cache."""
    paths = (
        [Path(path)] if path else [Path(p) for p in glob.glob(str(Path(GRADLE_JARS).expanduser()))]
    )
    for p in sorted(paths, key=lambda p: p.stat().st_mtime, reverse=True):
        if p.suffix == ".jar":
            with zipfile.ZipFile(p) as jar:
                tags = json.loads(jar.read(LAYOUT_IN_JAR))["field-tags"]
        else:
            tags = json.loads(p.read_text())["field-tags"]
        # Before allwpilib #9590 the origin was the blue corner, and no tag had a negative x.
        if path or any(t["pose"]["translation"]["x"] < 0 for t in tags):
            return tags
    raise LookupError(f"no centre-origin tag layout in {GRADLE_JARS}; pass layout=")


def _intrinsics(log, camera):
    matrix = log.at(vision.CAMERAS + camera + "/Intrinsics", math.inf)
    resolution = log.at(vision.SIM_VISION + camera + "/Resolution", math.inf)
    if matrix:
        fx, cx, fy, cy = matrix[0], matrix[2], matrix[4], matrix[5]
        if resolution:
            w, h = resolution
        else:
            # A real camera's principal point is near the centre; only the sim logs a resolution.
            w, h = round(2 * cx + 1), round(2 * cy + 1)
        return w, h, (fx, fy, cx, cy), "logged intrinsics"
    diagonal = log.at(vision.SIM_VISION + camera + "/DiagonalFov", math.inf)
    if resolution and diagonal:
        w, h = resolution
        source = "sim properties"
    else:
        w, h, diagonal = PLACEHOLDER
        source = f"placeholder {w}x{h}, {diagonal:g} deg"
    # What PhotonLib's SimCameraProperties.setCalibration(w, h, fovDiag) derives.
    tan = math.tan(math.radians(diagonal) / 2)
    fx = (w / 2 - 0.5) / (tan * w / math.hypot(w, h))
    fy = (h / 2 - 0.5) / (tan * h / math.hypot(w, h))
    return w, h, (fx, fy, w / 2 - 0.5, h / 2 - 0.5), source


def _sight(tag, eye, rotation, project, width, height, mesh, owner, sources):
    id_ = tag["ID"]
    centre, tag_rotation = _tag_pose(tag)
    if np.dot(eye - centre, tag_rotation[:, 0]) <= 0:
        return TagView(id_, "facing away")
    corners = _corners(tag)
    if any((rotation.T @ (c - eye))[0] <= 0 for c in corners):
        return TagView(id_, "behind the camera")
    if any(
        not (-0.5 <= x < width - 0.5 and -0.5 <= y < height - 0.5) for x, y in map(project, corners)
    ):
        return TagView(id_, "out of frame")
    to_corners = np.array(corners) - eye
    distances = np.linalg.norm(to_corners, axis=1)
    hits, ray_index, faces = mesh.ray.intersects_location(
        np.repeat([eye], 4, 0), to_corners / distances[:, None], multiple_hits=False
    )
    blockers = sorted(
        {
            sources[owner[f]]
            for hit, r, f in zip(hits, ray_index, faces)
            if np.linalg.norm(hit - eye) < distances[r] - OCCLUSION_MARGIN
        }
    )
    return TagView(id_, "hidden" if blockers else "visible", blockers)


def _draw(view, out, outlines, reported, camera):
    grey = np.where(np.isfinite(view.depth), 255 * (1 - np.clip(view.depth / FAR, 0, 1)), 0)
    image = Image.fromarray(grey.astype(np.uint8)).convert("RGB")
    image = image.resize((view.width * ZOOM, view.height * ZOOM), Image.NEAREST)
    draw = ImageDraw.Draw(image)

    def zoom(p):
        return ((p[0] + 0.5) * ZOOM, (p[1] + 0.5) * ZOOM)

    for id_, corners in outlines.items():
        colour = VISIBLE if view.tags[id_].status == "visible" else HIDDEN
        points = [zoom(c) for c in corners]
        draw.polygon(points, outline=colour, width=2)
        draw.text((points[2][0] + 3, points[2][1] - 12), str(id_), fill=colour)
    for corners in reported.values():
        for x, y in map(zoom, corners):
            draw.ellipse([x - 2, y - 2, x + 2, y + 2], fill=REPORTED)

    caption = (
        f"{camera} captured at {view.capture_seconds:.3f} s, {view.pose_source} pose, {view.intrinsics_source}; "
        f"depth white 0 m to black {FAR:g} m or no hit; green clear, red hidden, "
        f"yellow reported corners"
    )
    draw.text((4, 4), caption, fill=REPORTED)
    image.save(out)


def _collision_meshes(path):
    with open(path) as f:
        shapes = json.load(f)["shapes"]
    meshes, sources = [], []
    for s in shapes:
        if s["type"] == "convex_hull":
            mesh = trimesh.Trimesh(np.array(s["vertices"])).convex_hull
        else:
            transform = quaternion_matrix(s["quaternion_wxyz"])
            transform[:3, 3] = s["position"]
            if s["type"] == "box":
                mesh = trimesh.creation.box(extents=s["size"], transform=transform)
            else:
                mesh = trimesh.creation.cylinder(
                    radius=s["radius"], height=s["length"], transform=transform, sections=32
                )
        meshes.append(mesh)
        sources.append(s["source"])
    return meshes, sources


def _tag_pose(tag):
    t, q = tag["pose"]["translation"], tag["pose"]["rotation"]["quaternion"]
    return np.array([t["x"], t["y"], t["z"]]), quaternion_matrix([q["W"], q["X"], q["Y"], q["Z"]])[
        :3, :3
    ]


# A tag's local +X is its face normal.
def _corners(tag):
    centre, rotation = _tag_pose(tag)
    return [
        centre + rotation @ [0, sy * TAG_HALF_SIZE, sz * TAG_HALF_SIZE]
        for sy, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]


def _compose(pose, transform):
    rotation = quaternion_matrix(pose[3:])
    translation = np.array(pose[:3]) + rotation[:3, :3] @ transform[:3]
    w1, x1, y1, z1 = pose[3:]
    w2, x2, y2, z2 = transform[3:]
    quaternion = (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )
    return tuple(translation) + quaternion
