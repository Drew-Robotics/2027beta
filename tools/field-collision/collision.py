"""Field model to collision model: the rules, the marks, the shape fitting and its error.

No I/O here. field_collision.py loads the STEP, calls these, and writes the file.
Everything is metres. Bounds are in the WPILib field frame once the field transform is applied.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

import numpy as np
import trimesh

KEEP, IGNORE, UNSURE = "keep", "ignore", "unsure"
FORMAT_VERSION = 1


@dataclass
class Thresholds:
    tiny_max_extent_m: float = 0.06
    # The side-wall gates sit 5 mm past the carpet edge.
    off_carpet_margin_m: float = 0.03
    # Above the tallest field part, so the rule is off: the hub top, the chute doors and the driver
    # station panels sit above a 0.762 m robot and are wanted.
    max_robot_height_m: float = 3.5
    floor_band_m: float = 0.05
    large_footprint_m: float = 0.30
    ignore_name: str = (
        r"PEM|Tape|Gaff|\bnut\b|bolt|screw|Rivet|Washer|Cable Tie|Fuel|AprilTag|Vinyl|"
        r"Spacer|Bearing|Pulley|Shaft Collar|Quick Release Pin|Knob|Sensor Reflector|"
        r"Leveling Mount|SCORING TABLE|Playing Field Carpet|Aesthetic"
    )
    keep_name: str = r"^(FE|GE)-"
    tolerance_m: float = 0.02
    # 8 meets 2 cm on more parts, at three times the shapes.
    max_hulls_per_part: int = 3
    # An assembly this small is tried as one shape first: a bump's sheets and ribs make one ramp.
    group_max_extent_m: float = 2.5
    group_max_hulls: int = 16
    group_voxel_m: float = 0.015
    group_coacd_resolution_max: int = 150

    # Only these change a fit; the rest only change which parts are fitted.
    FIT_FIELDS = (
        "tolerance_m",
        "max_hulls_per_part",
        "max_robot_height_m",
        "group_max_hulls",
        "group_voxel_m",
        "group_coacd_resolution_max",
    )


@dataclass
class Node:
    path: str
    name: str
    parent: str | None
    children: list[str] = field(default_factory=list)
    geom: str | None = None
    lo: np.ndarray | None = None
    hi: np.ndarray | None = None
    tris: int = 0


@dataclass
class Carpet:
    half_x: float
    half_y: float


# ---------------------------------------------------------------- keep or ignore


def auto_rule(node: Node, carpet: Carpet, th: Thresholds) -> tuple[str, str]:
    """The rules in priority order. Returns (decision, the rule that decided)."""
    lo, hi = node.lo, node.hi
    ext = hi - lo
    # Parts only: an assembly named "Hub Side Panel Plastic and Vinyl" holds the real panel.
    m = re.search(th.ignore_name, node.name, re.IGNORECASE)
    if m and not node.children:
        return IGNORE, f"name: /{m.group(0)}/"
    g = th.off_carpet_margin_m
    if lo[0] > carpet.half_x + g or hi[0] < -carpet.half_x - g or lo[1] > carpet.half_y + g or hi[1] < -carpet.half_y - g:
        return IGNORE, "off carpet"
    if lo[2] > th.max_robot_height_m:
        return IGNORE, f"above {th.max_robot_height_m:.3f} m (bottom {lo[2]:.2f} m)"
    if ext.max() < th.tiny_max_extent_m:
        return IGNORE, f"tiny ({ext.max() * 1000:.0f} mm)"
    if lo[2] < th.floor_band_m and max(ext[0], ext[1]) > th.large_footprint_m:
        return KEEP, f"large on floor ({max(ext[0], ext[1]):.2f} m)"
    if re.search(th.keep_name, node.name):
        return KEEP, "name: FE/GE part"
    return UNSURE, "no rule fired"


def resolve(nodes: dict[str, Node], root: str, marks: dict[str, str], carpet: Carpet, th: Thresholds) -> dict[str, tuple[str, str]]:
    """Effective decision per node. A hand mark beats the rules and is inherited, and a child's own
    mark overrides it. A rule's ignore is inherited by the whole subtree."""
    out: dict[str, tuple[str, str]] = {}
    stack: list[tuple[str, tuple[str, str] | None, str | None]] = [(root, None, None)]
    while stack:
        p, hand, auto_ignore = stack.pop()
        n = nodes[p]
        if p in marks:
            hand = (marks[p], f"hand mark on {n.name}")
        if hand:
            out[p] = (hand[0], hand[1] if p in marks else f"inherited {hand[1]}")
        elif auto_ignore:
            out[p] = (IGNORE, f"inherited: {auto_ignore}")
        else:
            d, why = auto_rule(n, carpet, th)
            out[p] = (d, why)
            if d == IGNORE:
                auto_ignore = f"{why} on {n.name}"
        for c in n.children:
            stack.append((c, hand, auto_ignore))
    return out


def unsure_roots(nodes: dict[str, Node], decisions: dict[str, tuple[str, str]], root: str) -> list[str]:
    """The topmost unsure nodes no descendant rule settles: one click each to mark by hand."""
    out = []
    stack = [root]
    while stack:
        p = stack.pop()
        d, _ = decisions[p]
        if d == UNSURE and (not nodes[p].children or all(decisions[c][0] == UNSURE for c in nodes[p].children)):
            out.append(p)
            continue
        stack.extend(nodes[p].children)
    return out


def kept_bodies(nodes: dict[str, Node], decisions: dict[str, tuple[str, str]]) -> list[str]:
    """Bodies that become collision shapes. Unsure is kept: a missing wall is worse than an extra one."""
    return [p for p, n in nodes.items() if n.geom is not None and decisions[p][0] != IGNORE]


def choose_groups(nodes: dict[str, Node], root: str, bodies: list[str], th: Thresholds) -> dict[str, list[str]]:
    """The highest assemblies whose kept bodies fit in group_max_extent_m. Each is tried as one
    shape before its bodies are: per body, a bump's sheets and ribs make dozens of slivers."""
    kept = set(bodies)
    under: dict[str, list[str]] = {}
    for b in bodies:
        a = nodes[b].parent
        while a is not None:
            under.setdefault(a, []).append(b)
            a = nodes[a].parent
    groups: dict[str, list[str]] = {}
    stack = list(nodes[root].children)
    while stack:
        p = stack.pop()
        bs = under.get(p, [])
        if len(bs) >= 2:
            lo = np.min([nodes[b].lo for b in bs], 0)
            hi = np.max([nodes[b].hi for b in bs], 0)
            if (hi - lo).max() <= th.group_max_extent_m:
                groups[p] = bs
                continue
        if p not in kept:
            stack.extend(nodes[p].children)
    return groups


# ---------------------------------------------------------------- field frame


def measure_walls(section_segments: np.ndarray, starts: np.ndarray, axis: int) -> tuple[float, float]:
    """Inner wall positions along `axis` from a horizontal section of the boundary.

    `section_segments` is (n, 2, 3). `starts` are positions on the other axis to cast along from
    the field's centre line. Returns (min side, max side), each the median over the casts."""
    other = 1 - axis
    a, b = section_segments[:, 0], section_segments[:, 1]
    pos, neg = [], []
    # Past the hubs and trenches, which sit inside the walls.
    far = 5.0 if axis == 0 else 2.5
    for s in starts:
        crosses = (a[:, other] - s) * (b[:, other] - s) <= 0
        aa, bb = a[crosses], b[crosses]
        den = bb[:, other] - aa[:, other]
        t = np.where(np.abs(den) > 1e-12, (s - aa[:, other]) / np.where(den == 0, 1, den), 0.0)
        hit = aa[:, axis] + t * (bb[:, axis] - aa[:, axis])
        if (hit > far).any():
            pos.append(hit[hit > far].min())
        if (hit < -far).any():
            neg.append(hit[hit < -far].max())
    return float(np.median(np.round(neg, 3))), float(np.median(np.round(pos, 3)))


def field_transform(x_lo: float, x_hi: float, y_lo: float, y_hi: float, carpet_z: float, blue_x_sign: float) -> np.ndarray:
    """STEP frame to WPILib field frame: origin at the measured centre, +X toward blue, Z up."""
    t = np.eye(4)
    t[:3, 3] = [-(x_lo + x_hi) / 2, -(y_lo + y_hi) / 2, -carpet_z]
    if blue_x_sign < 0:
        t = trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1]) @ t
    return t


# ---------------------------------------------------------------- shapes


def floor_shape(carpet_x: float, carpet_y: float) -> dict:
    """The carpet is dropped by name, being decal-thin, so the floor is its own slab: top at z = 0,
    a metre past the carpet on every side so nothing drives off an edge."""
    t = np.eye(4)
    t[2, 3] = -0.05
    return {"type": "box", "size": [carpet_x + 2, carpet_y + 2, 0.1], "T": t.tolist()}


def shape_mesh(s: dict) -> trimesh.Trimesh:
    if s["type"] == "box":
        return trimesh.creation.box(extents=s["size"], transform=np.array(s["T"]))
    if s["type"] == "cylinder":
        return trimesh.creation.cylinder(radius=s["radius"], height=s["length"], transform=np.array(s["T"]), sections=48)
    return trimesh.Trimesh(np.array(s["vertices"])).convex_hull


def _inside_depth(m: trimesh.Trimesh, p: np.ndarray) -> np.ndarray:
    """Signed distance into a convex mesh, by its face planes: negative inside."""
    nrm, org = m.face_normals, m.triangles[:, 0]
    return ((p[:, None, :] - org[None]) * nrm[None]).sum(-1).max(1)


def shape_error(part: trimesh.Trimesh, shapes: list[dict], floor=None, n: int = 2000, seed: int = 0, ceiling: float = np.inf) -> tuple[float, float]:
    """(overreach, gap), each a sampled maximum in metres, counted only where a robot can be: from
    5 mm above the floor up to `ceiling`.

    overreach: shape surface, not buried in a sibling shape, to the part's surface.
    gap: part surface outside every shape, to the nearest shape surface."""

    def reach(p):
        if floor is None:
            return p
        h = (p - floor[0]) @ floor[1]
        return p[(h > 0.005) & (h < ceiling)]

    meshes = [shape_mesh(s) for s in shapes]
    rng = np.random.default_rng(seed)
    pa = part.sample(n, seed=rng) if part.area > 0 else part.vertices
    pa = np.vstack([pa, part.vertices[rng.choice(len(part.vertices), min(len(part.vertices), n), replace=False)]])
    pa = reach(pa)
    if not len(pa):
        return 0.0, 0.0

    depth = np.min([_inside_depth(m, pa) for m in meshes], axis=0)
    out = pa[depth > 1e-4]
    gap = 0.0
    if len(out):
        d = np.min(
            [np.concatenate([np.abs(trimesh.proximity.closest_point(m, out[c : c + 64])[1]) for c in range(0, len(out), 64)]) for m in meshes],
            axis=0,
        )
        gap = float(d.max())

    total_area = sum(m.area for m in meshes)
    over = 0.0
    q = trimesh.proximity.ProximityQuery(part)
    for i, m in enumerate(meshes):
        ps = m.sample(max(50, int(n * m.area / total_area)), seed=rng)
        if len(meshes) > 1:
            others = [_inside_depth(o, ps) for j, o in enumerate(meshes) if j != i]
            ps = ps[np.min(others, axis=0) > -1e-3]
        ps = reach(ps)
        # In chunks: a large flat part's faces overlap every query box and trimesh refuses the lot.
        for c in range(0, len(ps), 64):
            over = max(over, float(np.abs(q.on_surface(ps[c : c + 64])[1]).max()))
    return over, gap


def fit_shapes(part: trimesh.Trimesh, th: Thresholds, coacd_fn=None, truth=None, floor=None) -> tuple[list[dict], float, float, str]:
    """The cheapest of box, cylinder, one hull and CoACD hulls that fits the tolerance, or else the
    closest. Fits `part`, which may be decimated, and measures against `truth`, the full
    tessellation. Returns (shapes in the part's frame, overreach, gap, kind). Never a raw mesh."""
    truth = part if truth is None else truth
    tol = th.tolerance_m
    tried = []
    t, ext = trimesh.bounds.oriented_bounds(part, ordered=False)
    tried.append(([{"type": "box", "T": np.linalg.inv(t).tolist(), "size": ext.tolist()}], "box"))
    try:
        c = trimesh.bounds.minimum_cylinder(part)
        tried.append(([{"type": "cylinder", "T": c["transform"].tolist(), "radius": float(c["radius"]), "length": float(c["height"])}], "cylinder"))
    except Exception:  # noqa: BLE001 - trimesh raises several types for a part no cylinder suits
        pass
    tried.append(([{"type": "convex_hull", "vertices": part.convex_hull.vertices.tolist()}], "hull"))
    best = None
    for shapes, kind in tried:
        o, g = shape_error(truth, shapes, floor, ceiling=th.max_robot_height_m)
        if max(o, g) <= tol:
            return shapes, o, g, kind
        if best is None or max(o, g) < max(best[1], best[2]):
            best = (shapes, o, g, kind)
    if coacd_fn is not None and th.max_hulls_per_part > 1:
        hulls = coacd_fn(part)
        if hulls:
            shapes = [{"type": "convex_hull", "vertices": h.tolist()} for h in hulls]
            o, g = shape_error(truth, shapes, floor, ceiling=th.max_robot_height_m)
            if max(o, g) < max(best[1], best[2]):
                return shapes, o, g, f"coacd x{len(shapes)}"
    return best


def drop_covered(bodies: list[tuple[str, list[dict], np.ndarray]], tol: float, frac: float = 0.98) -> tuple[list[str], dict[str, str]]:
    """Largest first, a body whose surface samples lie, within tol, inside shapes already accepted
    is dropped as covered. Field frame in; (kept paths, {dropped: the body covering it}) out."""
    order = sorted(bodies, key=lambda b: -sum(float(shape_mesh(s).volume) for s in b[1]))
    accepted: list[tuple[str, trimesh.Trimesh, np.ndarray, np.ndarray]] = []
    kept, dropped = [], {}
    for path, shapes, pts in order:
        lo, hi = pts.min(0) - tol, pts.max(0) + tol
        inside = np.zeros(len(pts), bool)
        by = None
        for other, m, mlo, mhi in accepted:
            if (mlo > hi).any() or (mhi < lo).any():
                continue
            hit = _inside_depth(m, pts) < tol
            if hit.any():
                inside |= hit
                by = other
            if inside.mean() >= frac:
                break
        if inside.mean() >= frac:
            dropped[path] = by
            continue
        kept.append(path)
        for s in shapes:
            m = shape_mesh(s)
            accepted.append((path, m, m.bounds[0], m.bounds[1]))
    return kept, dropped


def transform_shape(s: dict, m: np.ndarray) -> dict:
    s = dict(s)
    if "T" in s:
        s["T"] = (m @ np.array(s["T"])).tolist()
    else:
        s["vertices"] = trimesh.transform_points(np.array(s["vertices"]), m).tolist()
    return s


def to_output(s: dict, source: str) -> dict:
    """One shape in the file's format: a pose as position and quaternion (w, x, y, z), a cylinder's
    axis along its local Z, a hull as its vertices in the field frame."""
    o = {"type": s["type"], "source": source}
    if "T" in s:
        t = np.array(s["T"])
        o["position"] = t[:3, 3].round(5).tolist()
        o["quaternion_wxyz"] = trimesh.transformations.quaternion_from_matrix(t).round(6).tolist()
        if s["type"] == "box":
            o["size"] = np.round(s["size"], 5).tolist()
        else:
            o["radius"], o["length"] = round(s["radius"], 5), round(s["length"], 5)
    else:
        o["vertices"] = np.round(s["vertices"], 5).tolist()
    return o
