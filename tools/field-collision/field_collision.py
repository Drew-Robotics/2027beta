# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["trimesh[easy]", "cascadio", "viser", "coacd", "numpy", "scipy", "fast-simplification"]
# ///
"""Turns FIRST's field model (the full-field STEP) into the simulation's collision model.

    uv run tools/field-collision/field_collision.py tools/field-collision/seasons/2026-rebuilt.json
    uv run tools/field-collision/field_collision.py <season> --gui     # then mark parts at :8080

See README.md next to this file.
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import os
import pickle
import re
import sys
import time
import urllib.request
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).parent))
import collision as C  # noqa: E402

CACHE = Path.home() / ".cache" / "field-collision"
REPO = Path(__file__).resolve().parents[2]
# Above this many faces a part is decimated before fitting; the error is still measured on all of them.
FIT_FACES = 20000
GROUP_FIT_FACES = 60000
GROUP_TRUTH_FACES = 300000
T0 = time.time()


def say(msg: str) -> None:
    print(f"[{time.time() - T0:6.1f}s] {msg}", flush=True)


@dataclasses.dataclass
class Season:
    """One season's inputs, kept in the repo: where the STEP is, the carpet, the thresholds, the
    hand marks and where the collision model goes."""

    path: Path
    name: str
    step_url: str
    carpet_m: tuple[float, float]
    output: Path
    thresholds: C.Thresholds
    marks: dict[str, str]

    @staticmethod
    def read(path: Path) -> Season:
        d = json.loads(path.read_text())
        return Season(
            path=path,
            name=d["name"],
            step_url=d["step_url"],
            carpet_m=tuple(d["carpet_m"]),
            output=REPO / d["output"],
            thresholds=C.Thresholds(**d.get("thresholds", {})),
            marks=d.get("marks", {}),
        )

    def write(self) -> None:
        d = json.loads(self.path.read_text())
        defaults = dataclasses.asdict(C.Thresholds())
        d["thresholds"] = {k: v for k, v in dataclasses.asdict(self.thresholds).items() if v != defaults[k]}
        d["marks"] = dict(sorted(self.marks.items()))
        self.path.write_text(json.dumps(d, indent=2, ensure_ascii=True) + "\n")


# ---------------------------------------------------------------- loading


def fetch_step(season: Season, step: Path | None) -> Path:
    if step is not None:
        return step
    CACHE.mkdir(parents=True, exist_ok=True)
    cached = CACHE / f"{season.name}.step"
    if not cached.exists():
        say(f"downloading {season.step_url}")
        urllib.request.urlretrieve(season.step_url, cached)
    return cached


def load_scene(step: Path, tol_linear: float) -> trimesh.Scene:
    import cascadio

    glb = CACHE / f"{step.stem}-{sha256(step)[:12]}-{tol_linear}.glb"
    if not glb.exists():
        # cascadio meshes the whole file, Fuel and fasteners included; culling waits for the tree.
        say(f"tessellating {step} at {tol_linear} m")
        cascadio.step_to_glb(str(step), str(glb), tol_linear=tol_linear, tol_angular=0.5)
    say("loading the tessellation")
    return trimesh.load(str(glb))


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def build_tree(scene: trimesh.Scene) -> tuple[dict[str, C.Node], str, dict[str, np.ndarray]]:
    g = scene.graph
    children = g.transforms.children
    root = children[g.base_frame][0]
    nodes: dict[str, C.Node] = {}
    world: dict[str, np.ndarray] = {}
    with_geometry = set(g.nodes_geometry)

    def clean(s: str) -> str:
        return s.encode("utf-8", "replace").decode("utf-8").replace("�", "?")

    order = []
    stack = [(root, None)]
    while stack:
        n, parent = stack.pop()
        nodes[n] = C.Node(path=n, name=clean(re.sub(r"_\d+$", "", n)), parent=parent, children=list(children.get(n, [])))
        order.append(n)
        if n in with_geometry:
            t, gname = g[n]
            m = scene.geometry[gname]
            v = trimesh.transform_points(m.vertices, t)
            nodes[n].geom, nodes[n].lo, nodes[n].hi, nodes[n].tris = gname, v.min(0), v.max(0), len(m.faces)
            world[n] = t
        for c in children.get(n, []):
            stack.append((c, n))
    for n in reversed(order):
        node = nodes[n]
        los = [nodes[c].lo for c in node.children if nodes[c].lo is not None] + ([node.lo] if node.lo is not None else [])
        his = [nodes[c].hi for c in node.children if nodes[c].hi is not None] + ([node.hi] if node.hi is not None else [])
        if los:
            node.lo, node.hi = np.min(los, 0), np.max(his, 0)
            node.tris += sum(nodes[c].tris for c in node.children)
    return nodes, root, world


def subtree_bodies(nodes: dict[str, C.Node], p: str) -> list[str]:
    out, stack = [], [p]
    while stack:
        x = stack.pop()
        if nodes[x].geom is not None:
            out.append(x)
        stack.extend(nodes[x].children)
    return out


def measure_frame(scene, nodes, root, world, carpet_m) -> tuple[np.ndarray, dict]:
    """Measures the STEP's frame against the field rather than assuming it: the inner walls from a
    section of the perimeter 0.3 m up, and which end is blue from the alliance parts' names."""
    tops = nodes[root].children
    carpet = [p for p in tops if re.search(r"Carpet$|Playing Field Carpet", nodes[p].name)]
    carpet_z = float(max(nodes[p].hi[2] for p in carpet))
    perimeter = [p for p in tops if "Perimeter" in nodes[p].name]
    segments = []
    for p in perimeter:
        for b in subtree_bodies(nodes, p):
            m = scene.geometry[nodes[b].geom].copy()
            m.apply_transform(world[b])
            s = trimesh.intersections.mesh_plane(m, [0, 0, 1], [0, 0, carpet_z + 0.3])
            if len(s):
                segments.append(s)
    segments = np.concatenate(segments)
    x_lo, x_hi = C.measure_walls(segments, np.linspace(-3, 3, 61), axis=0)
    y_lo, y_hi = C.measure_walls(segments, np.linspace(-2.5, 2.5, 51), axis=1)

    def mean_x(pattern):
        return float(np.mean([(nodes[p].lo[0] + nodes[p].hi[0]) / 2 for p in tops if re.search(pattern, nodes[p].name)]))

    blue, red = mean_x(r"\bBlue\b"), mean_x(r"\bRed\b")
    transform = C.field_transform(x_lo, x_hi, y_lo, y_hi, carpet_z, np.sign(blue - red))
    info = {
        "step_inner_walls_x": [x_lo, x_hi],
        "step_inner_walls_y": [y_lo, y_hi],
        "measured_carpet_m": [round(x_hi - x_lo, 4), round(y_hi - y_lo, 4)],
        "expected_carpet_m": list(carpet_m),
        "step_origin_offset_m": [(x_lo + x_hi) / 2, (y_lo + y_hi) / 2, carpet_z],
        "rotated_180": bool(blue < red),
    }
    measured = np.array(info["measured_carpet_m"])
    if np.abs(measured - np.array(carpet_m)).max() > 0.02:
        raise SystemExit(f"the walls measure {measured.tolist()} m, not the season's carpet {list(carpet_m)} m")
    return transform, info


def to_field_bounds(nodes: dict[str, C.Node], transform: np.ndarray) -> None:
    for n in nodes.values():
        if n.lo is None:
            continue
        corners = np.array([[x, y, z] for x in (n.lo[0], n.hi[0]) for y in (n.lo[1], n.hi[1]) for z in (n.lo[2], n.hi[2])])
        corners = trimesh.transform_points(corners, transform)
        n.lo, n.hi = corners.min(0), corners.max(0)


# ---------------------------------------------------------------- fitting


def run_coacd(part: trimesh.Trimesh, th: C.Thresholds, resolution: int = 40, max_hulls: int | None = None) -> list[np.ndarray]:
    import coacd

    coacd.set_log_level("error")
    diagonal = float(np.linalg.norm(part.extents))
    mesh = coacd.Mesh(part.vertices, part.faces)
    # CoACD's threshold is concavity relative to the mesh scaled to a unit box.
    result = coacd.run_coacd(
        mesh,
        threshold=max(0.01, min(0.2, th.tolerance_m / diagonal)),
        max_convex_hull=max_hulls or th.max_hulls_per_part,
        preprocess_mode="auto",
        resolution=resolution,
        mcts_iterations=60,
        mcts_max_depth=2,
        merge=True,
        seed=1,
    )
    return [np.asarray(v) for v, _ in result]


def fit_job(args):
    key, vertices, faces, th, floor = args
    truth = trimesh.Trimesh(vertices, faces, process=True)
    part = truth
    if len(part.faces) > FIT_FACES:
        decimated = part.simplify_quadric_decimation(face_count=FIT_FACES)
        if len(decimated.faces) > 0:
            part = decimated
    shapes, over, gap, kind = C.fit_shapes(part, th, coacd_fn=lambda p: run_coacd(p, th), truth=truth, floor=floor)
    samples = truth.sample(400, seed=np.random.default_rng(0)) if truth.area > 0 else truth.vertices
    return key, (shapes, over, gap, kind, samples)


def group_job(args):
    path, vertices, faces, th = args
    truth = trimesh.Trimesh(vertices, faces, process=False)
    # The whole hub as one group is millions of faces; trimesh's proximity query refuses that.
    if len(truth.faces) > GROUP_TRUTH_FACES:
        truth = truth.simplify_quadric_decimation(face_count=GROUP_TRUTH_FACES)
    floor = (np.zeros(3), np.array([0.0, 0, 1]))
    resolution = int(min(th.group_coacd_resolution_max, max(40, truth.extents.max() / th.group_voxel_m)))
    part = truth.simplify_quadric_decimation(face_count=GROUP_FIT_FACES) if len(truth.faces) > GROUP_FIT_FACES else truth
    try:
        shapes, over, gap, kind = C.fit_shapes(
            part, th, coacd_fn=lambda p: run_coacd(p, th, resolution, th.group_max_hulls), truth=truth, floor=floor
        )
    except MemoryError:
        # Too big to measure as one; its bodies are fitted one by one instead.
        shapes, over, gap, kind = [], float("inf"), float("inf"), "too big"
    return path, (shapes, over, gap, kind, truth.sample(400, seed=np.random.default_rng(0)))


def fit_groups(scene, nodes, world, transform, groups, th, cache):
    """One shape for each group that fits the tolerance in no more shapes than it has bodies."""
    jobs, keys = [], {}
    for g, bodies in groups.items():
        parts = []
        for b in bodies:
            m = scene.geometry[nodes[b].geom].copy()
            m.apply_transform(transform @ world[b])
            parts.append(m)
        merged = trimesh.util.concatenate(parts)
        keys[g] = "group:" + geometry_key(merged)
        if keys[g] not in cache:
            jobs.append((g, merged.vertices, merged.faces, th))
    say(f"trying {len(groups)} assemblies as one shape each ({len(groups) - len(jobs)} from the cache)")
    if jobs:
        with ProcessPoolExecutor(max_workers=os.cpu_count()) as pool:
            for g, fitted in pool.map(group_job, jobs, chunksize=1):
                cache[keys[g]] = fitted
    whole, rows = {}, []
    for g, bodies in groups.items():
        shapes, over, gap, kind, samples = cache[keys[g]]
        if max(over, gap) <= th.tolerance_m and len(shapes) <= len(bodies):
            whole[g] = bodies
            rows.append((g, shapes, over, gap, f"group {kind}", samples))
    say(f"{len(whole)} assemblies went in whole")
    return whole, rows


def fit_cache_path(th: C.Thresholds) -> Path:
    """A fit depends on the fitting code and the fit thresholds, not on the keep rules, so a rule
    change reuses every fit and an edit to the fitting code starts afresh."""
    fit = {k: getattr(th, k) for k in C.Thresholds.FIT_FIELDS}
    source = (Path(__file__).parent / "collision.py").read_bytes() + Path(__file__).read_bytes()
    signature = hashlib.sha1(source + json.dumps(fit, sort_keys=True).encode()).hexdigest()[:12]
    return CACHE / f"fits-{signature}.pkl"


def load_fit_cache(th: C.Thresholds) -> dict:
    p = fit_cache_path(th)
    # Our own cache, written by save_fit_cache from this same code.
    return pickle.loads(p.read_bytes()) if p.exists() else {}  # noqa: S301


def save_fit_cache(th: C.Thresholds, cache: dict) -> None:
    CACHE.mkdir(parents=True, exist_ok=True)
    fit_cache_path(th).write_bytes(pickle.dumps(cache))


def geometry_key(m: trimesh.Trimesh) -> str:
    return hashlib.sha1(np.round(m.vertices, 5).tobytes() + m.faces.tobytes()).hexdigest()


def fit_all(scene, nodes, root, world, transform, bodies, th, cache: dict):
    """Fits the small assemblies whole where they fit, then each remaining body, once per distinct
    geometry and floor, then drops the bodies already inside bigger ones. Returns
    [(node, shapes in the field frame, overreach, gap, kind)]."""
    groups = C.choose_groups(nodes, root, bodies, th)
    whole, group_rows = fit_groups(scene, nodes, world, transform, groups, th, cache)
    inside = {b for bs in whole.values() for b in bs}
    bodies = [b for b in bodies if b not in inside]
    jobs, keys = {}, {}
    for b in bodies:
        m = scene.geometry[nodes[b].geom]
        inverse = np.linalg.inv(transform @ world[b])
        # The floor in the part's own frame, so the error counts only what a robot can reach.
        floor = (trimesh.transform_points([[0, 0, 0]], inverse)[0], inverse[:3, :3] @ [0, 0, 1])
        k = geometry_key(m) + str(np.round(np.r_[floor[1], floor[0] @ floor[1]], 3))
        keys[b] = k
        if k not in cache and k not in jobs:
            jobs[k] = (k, m.vertices, m.faces, th, floor)
    say(f"fitting {len(jobs)} geometries for {len(bodies)} bodies ({len(bodies) - len(jobs)} from copies or the cache)")
    if jobs:
        with ProcessPoolExecutor(max_workers=os.cpu_count()) as pool:
            for i, (k, fitted) in enumerate(pool.map(fit_job, jobs.values(), chunksize=1)):
                cache[k] = fitted
                if (i + 1) % 100 == 0:
                    say(f"  fitted {i + 1}/{len(jobs)}")
    rows = list(group_rows)
    for b in bodies:
        shapes, over, gap, kind, samples = cache[keys[b]]
        m = transform @ world[b]
        rows.append((b, [C.transform_shape(s, m) for s in shapes], over, gap, kind, trimesh.transform_points(samples, m)))
    kept, dropped = C.drop_covered([(r[0], r[1], r[5]) for r in rows], th.tolerance_m)
    say(f"dropped {len(dropped)} bodies that sit inside bigger ones")
    keep = set(kept)
    return [r[:5] for r in rows if r[0] in keep]


# ---------------------------------------------------------------- output


def write_model(season: Season, rows, info, step: Path) -> int:
    shapes = [C.to_output(C.floor_shape(*season.carpet_m), "floor")]
    shapes += [C.to_output(s, b) for b, ss, *_ in rows for s in ss]
    doc = {
        "version": C.FORMAT_VERSION,
        "season": season.name,
        "source": {"step_url": season.step_url, "step_sha256": sha256(step)},
        "frame": "WPILib field frame: origin at field centre, +X toward the blue alliance wall, Z up, metres",
        "frame_measurement": info,
        "tolerance_m": season.thresholds.tolerance_m,
        "shapes": shapes,
    }
    season.output.parent.mkdir(parents=True, exist_ok=True)
    season.output.write_text(json.dumps(doc, separators=(",", ":"), ensure_ascii=True) + "\n")
    return len(shapes)


def report(rows, th: C.Thresholds) -> None:
    kinds = Counter(re.sub(r" x\d+", "", r[4]) for r in rows)
    err = np.array([max(r[2], r[3]) for r in rows]) if rows else np.zeros(1)
    say(f"{sum(len(r[1]) for r in rows)} shapes from {len(rows)} bodies; {dict(kinds)}")
    say(
        f"within {th.tolerance_m * 100:.0f} cm: {(err <= th.tolerance_m).sum()}/{len(rows)}; "
        f"median {np.median(err) * 1000:.1f} mm, p90 {np.percentile(err, 90) * 1000:.1f} mm, max {err.max() * 1000:.1f} mm"
    )
    for e, b, kind in sorted(((max(r[2], r[3]), r[0], r[4]) for r in rows), reverse=True)[:8]:
        say(f"  worst {e * 1000:7.1f} mm  {kind:10s} {b}")


def decide(season: Season, nodes, root, verbose: bool = True):
    carpet = C.Carpet(season.carpet_m[0] / 2, season.carpet_m[1] / 2)
    decisions = C.resolve(nodes, root, season.marks, carpet, season.thresholds)
    bodies = C.kept_bodies(nodes, decisions)
    unsure = C.unsure_roots(nodes, decisions, root)
    if verbose:
        rules = Counter()
        for p, (d, why) in decisions.items():
            if nodes[p].geom is not None:
                rules[(d, re.sub(r" on .*| \(.*", "", why))] += 1
        for (d, why), count in sorted(rules.items(), key=lambda kv: -kv[1]):
            say(f"  {count:5d}  {d:7s} {why}")
        say(f"kept {len(bodies)} bodies; {len(unsure)} unsure subtrees to mark by hand")
    return decisions, bodies, unsure


class Pipeline:
    """Everything up to the fits, held so the GUI can refit after a mark without reloading."""

    def __init__(self, season: Season, step: Path, tol_linear: float):
        self.season = season
        self.step = step
        self.scene = load_scene(step, tol_linear)
        self.nodes, self.root, self.world = build_tree(self.scene)
        say(f"{len(self.nodes)} nodes, {sum(n.geom is not None for n in self.nodes.values())} bodies")
        self.transform, self.info = measure_frame(self.scene, self.nodes, self.root, self.world, season.carpet_m)
        say(f"frame: walls x {self.info['step_inner_walls_x']}, y {self.info['step_inner_walls_y']}, rotated {self.info['rotated_180']}")
        to_field_bounds(self.nodes, self.transform)
        self.cache_path = fit_cache_path(season.thresholds)
        self.cache = load_fit_cache(season.thresholds)

    def run(self):
        """Decides, fits and writes the model and the season file. The GUI calls it again after
        marks or thresholds change."""
        decisions, bodies, _ = decide(self.season, self.nodes, self.root)
        th = self.season.thresholds
        if fit_cache_path(th) != self.cache_path:
            self.cache, self.cache_path = load_fit_cache(th), fit_cache_path(th)
        rows = fit_all(self.scene, self.nodes, self.root, self.world, self.transform, bodies, th, self.cache)
        save_fit_cache(th, self.cache)
        report(rows, th)
        count = write_model(self.season, rows, self.info, self.step)
        self.season.write()
        say(f"wrote {count} shapes to {self.season.output.relative_to(REPO)}")
        return decisions, rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("season", type=Path, help="a season file, e.g. tools/field-collision/seasons/2026-rebuilt.json")
    parser.add_argument("--step", type=Path, help="a local STEP instead of the season's URL")
    parser.add_argument("--tol-linear", type=float, default=0.005, help="tessellation tolerance, metres")
    parser.add_argument("--gui", action="store_true", help="serve the marking GUI after the first write")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    season = Season.read(args.season)
    pipeline = Pipeline(season, fetch_step(season, args.step), args.tol_linear)
    decisions, rows = pipeline.run()
    say(f"STEP to file in {time.time() - T0:.0f} s")
    if args.gui:
        import gui

        gui.serve(pipeline, decisions, rows, args.port)


if __name__ == "__main__":
    main()
