# field-collision

Turns FIRST's field model (the full-field STEP) into the collision model the simulation drives
on: `src/main/deploy/field/<season>-collision.json`. [ADR 0016](../../docs/adr/0016-contact-physics-behind-the-sim-seam.md)
says why.

The output is committed. Building, testing and simulating read it from the deploy directory and
never run this tool. Run it only when FIRST publishes a new field model, when a new season starts,
or to change which parts count.

## Running it

Needs [uv](https://docs.astral.sh/uv/). The first run downloads the STEP (about 36 MB) and
tessellates it, then fits every part. That takes about 5 minutes on an M-series Mac. Later runs
reuse what is cached under `~/.cache/field-collision`.

```bash
uv run tools/field-collision/field_collision.py tools/field-collision/seasons/2026-rebuilt.json
```

To decide parts by hand, add `--gui` and open <http://127.0.0.1:8080>. The GUI shows:

- the part tree;
- the kept parts, green for kept by a rule and yellow for unsure;
- the collision shapes, in orange.

Mark an assembly keep or ignore and its children inherit the mark. **Refit** rewrites the
collision model and the season file. Commit both.

## The season file

`seasons/<season>.json` is everything that decides the output besides the STEP:

| key | what |
|---|---|
| `step_url` | where FIRST publishes the field model |
| `carpet_m` | the carpet's length and width; the measured walls must agree within 2 cm |
| `output` | the collision model's path, from the repo root |
| `thresholds` | only where a threshold differs from `collision.Thresholds` |
| `marks` | hand marks, part path to `keep` or `ignore` |

## How a part is decided

The first rule that matches decides. A hand mark beats every rule.

1. A part whose name matches `ignore_name` (fasteners, tape, Fuel, AprilTags) is ignored.
2. Anything wholly off the carpet is ignored.
3. Anything wholly above `max_robot_height_m` is ignored.
4. A part smaller than `tiny_max_extent_m` is ignored.
5. Anything on the floor wider than `large_footprint_m` is kept.
6. A part named `FE-` or `GE-` is kept.
7. Anything left is unsure, and is kept. A missing wall is worse than an extra one.

## How a part is fitted

Each kept part gets the cheapest fit within `tolerance_m` (2 cm), tried in this order:

1. one box;
2. one cylinder;
3. one convex hull;
4. up to `max_hulls_per_part` hulls from [CoACD](https://github.com/SarahWeiii/CoACD).

If nothing fits, the part gets the closest of those. It never gets a raw mesh.

The error is measured only from 5 mm above the floor up to the robot's height. Both directions
count: shape the part does not have, and part the shapes miss.

Two more steps before fitting part by part:

- A small assembly is tried whole first, because a bump made of sheets and ribs fits as one ramp.
- A part already inside a bigger part's shapes is dropped.

## The format

One JSON object, compact. Version 1:

| key | what |
|---|---|
| `version` | `1`; `CollisionModelFile` refuses any other |
| `season`, `source` | the season, the STEP's URL and SHA-256 |
| `frame` | the WPILib field frame: origin at field centre, +X toward the blue alliance wall, Z up, metres |
| `frame_measurement` | the walls as measured in the STEP's own frame |
| `tolerance_m` | the fit tolerance |
| `shapes` | the shapes, the floor first |

Each shape has a `type` and a `source`, the STEP part it came from. The rest depends on the type:

| `type` | fields |
|---|---|
| `box` | `position`, `quaternion_wxyz`, `size` (full lengths) |
| `cylinder` | `position`, `quaternion_wxyz`, `radius`, `length`; its axis is its local Z |
| `convex_hull` | `vertices`, already in the field frame |

`first.robot.CollisionModelFile` reads it. A change to the format bumps `version` in
`collision.py` and in `CollisionModelFile` together.

## Tests

```bash
uv run --with 'trimesh[easy]' --with numpy --with scipy python -m unittest discover -s tools/field-collision/tests
```

CI runs the same command.
