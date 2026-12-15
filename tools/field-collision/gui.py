"""The marking GUI: the part tree as a navigator, the field model in grey, kept bodies coloured by
decision and the collision shapes in orange. Click a kept body in 3D to jump to it in the tree.

Marks and thresholds go to the season file on every refit, so they are committed with the model.
"""

from __future__ import annotations

import re
import time

import numpy as np
import trimesh
import viser

import collision as C

COLORS = {C.KEEP: (80, 190, 90), C.UNSURE: (240, 200, 40), C.IGNORE: (150, 150, 150)}


def _small(m: trimesh.Trimesh, faces: int) -> trimesh.Trimesh:
    if len(m.faces) <= faces:
        return m
    s = m.simplify_quadric_decimation(face_count=faces)
    return s if len(s.faces) else m


def serve(pipeline, decisions, rows, port: int) -> None:
    scene, nodes, root, world = pipeline.scene, pipeline.nodes, pipeline.root, pipeline.world
    season = pipeline.season
    th, marks = season.thresholds, season.marks
    server = viser.ViserServer(host="127.0.0.1", port=port)
    print(f"GUI: http://127.0.0.1:{port}", flush=True)
    state = {"cur": root, "dec": decisions, "rows": rows}

    def field_mesh(b, faces):
        m = _small(scene.geometry[nodes[b].geom], faces).copy()
        m.apply_transform(pipeline.transform @ world[b])
        return m

    # Context only: what was ignored for where it is or how high, not fasteners or Fuel.
    context = []
    for p, n in nodes.items():
        if n.geom is None or decisions[p][0] != C.IGNORE:
            continue
        if re.search(r"name:|tiny", decisions[p][1]) or (n.hi - n.lo).max() < 0.1:
            continue
        context.append(field_mesh(p, 1500))
    if context:
        m = trimesh.util.concatenate(context)
        server.scene.add_mesh_simple("/field_model", m.vertices, m.faces, color=(170, 170, 175), opacity=0.35)

    body_handles: dict[str, viser.MeshHandle] = {}
    shape_handles: list = []

    def draw_bodies():
        d = state["dec"]
        for p, n in nodes.items():
            if n.geom is None:
                continue
            want = d[p][0] != C.IGNORE
            h = body_handles.get(p)
            if want and h is None:
                m = field_mesh(p, 4000)
                h = server.scene.add_mesh_simple(f"/bodies/{len(body_handles)}", m.vertices, m.faces, color=COLORS[d[p][0]])
                h.on_click(lambda e, p=p: go(p))
                body_handles[p] = h
            if h is not None:
                h.visible = want and show_bodies.value
                h.color = COLORS[d[p][0]]

    def draw_shapes():
        for h in shape_handles:
            h.remove()
        shape_handles.clear()
        floor = C.shape_mesh(C.floor_shape(*season.carpet_m))
        shape_handles.append(
            server.scene.add_mesh_simple(
                "/shapes/floor", floor.vertices, floor.faces, color=(60, 120, 230), opacity=0.35, flat_shading=True, visible=show_shapes.value
            )
        )
        for i, (_, shapes, *_rest) in enumerate(state["rows"]):
            for j, s in enumerate(shapes):
                m = C.shape_mesh(s)
                shape_handles.append(
                    server.scene.add_mesh_simple(
                        f"/shapes/{i}_{j}", m.vertices, m.faces, color=(255, 120, 20), opacity=0.55, flat_shading=True, visible=show_shapes.value
                    )
                )

    with server.gui.add_folder("Layers"):
        show_bodies = server.gui.add_checkbox("Kept bodies (green keep, yellow unsure)", True)
        show_shapes = server.gui.add_checkbox("Collision shapes (orange)", True)
    show_bodies.on_update(lambda _: draw_bodies())
    show_shapes.on_update(lambda _: [setattr(h, "visible", show_shapes.value) for h in shape_handles])

    with server.gui.add_folder("Part tree"):
        info_md = server.gui.add_markdown("")
        kids = server.gui.add_dropdown("Children", ["-"])
        b_open = server.gui.add_button("Open child")
        b_up = server.gui.add_button("Up to parent")
        b_keep = server.gui.add_button("Mark keep (children inherit)", color="green")
        b_ignore = server.gui.add_button("Mark ignore (children inherit)", color="red")
        b_clear = server.gui.add_button("Clear mark")
        unsure_dd = server.gui.add_dropdown("Jump to unsure", ["-"])

    with server.gui.add_folder("Rules"):
        numbers = {k: server.gui.add_number(k, v, step=0.001) for k, v in th.__dict__.items() if isinstance(v, float)}
        texts = {k: server.gui.add_text(k, v) for k, v in th.__dict__.items() if isinstance(v, str)}
        b_apply = server.gui.add_button("Apply rules (no refit)")
        b_refit = server.gui.add_button("Refit and write the collision model", color="orange")
        status = server.gui.add_markdown("")

    box = {"h": None}

    def label(p):
        d, why = state["dec"][p]
        tag = {C.KEEP: "K", C.IGNORE: "-", C.UNSURE: "?"}[d]
        return f"[{tag}{'*' if p in marks else ''}] {nodes[p].name[:48]} | {why[:40]} || {p}"

    def go(p):
        state["cur"] = p
        n = nodes[p]
        d, why = state["dec"][p]
        chain, a = [], p
        while a is not None:
            chain.append(nodes[a].name[:40])
            a = nodes[a].parent
        info_md.content = (
            f"**{n.name}**\n\n{' / '.join(reversed(chain))}\n\n"
            f"decision **{d}**: {why}  \nhand mark: {marks.get(p, 'none')}  \n"
            f"bounds z {n.lo[2]:.3f}..{n.hi[2]:.3f} m, extent {np.round(n.hi - n.lo, 3).tolist()}, "
            f"{n.tris:,} tris, {len(n.children)} children"
        )
        kids.options = [label(c) for c in n.children] or ["-"]
        if box["h"] is not None:
            box["h"].remove()
        box["h"] = server.scene.add_box(
            "/selected", color=(40, 120, 255), dimensions=tuple(np.maximum(n.hi - n.lo, 0.01)), position=tuple((n.hi + n.lo) / 2), wireframe=True
        )

    def recompute():
        from field_collision import decide

        state["dec"], kept, unsure = decide(season, nodes, root, verbose=False)
        unsure_dd.options = [label(u) for u in unsure] or ["-"]
        draw_bodies()
        go(state["cur"])
        status.content = (
            f"{len(kept)} kept bodies, {len(unsure)} unsure, {len(marks)} hand marks; "
            f"{sum(len(r[1]) for r in state['rows'])} shapes"
        )

    def path_of(option):
        return option.split(" || ")[-1] if " || " in option else None

    b_open.on_click(lambda _: path_of(kids.value) and go(path_of(kids.value)))
    b_up.on_click(lambda _: nodes[state["cur"]].parent and go(nodes[state["cur"]].parent))
    unsure_dd.on_update(lambda _: path_of(unsure_dd.value) and go(path_of(unsure_dd.value)))

    def mark(value):
        if value is None:
            marks.pop(state["cur"], None)
        else:
            marks[state["cur"]] = value
        recompute()

    b_keep.on_click(lambda _: mark(C.KEEP))
    b_ignore.on_click(lambda _: mark(C.IGNORE))
    b_clear.on_click(lambda _: mark(None))

    def apply(_):
        for k, h in numbers.items():
            setattr(th, k, float(h.value))
        for k, h in texts.items():
            setattr(th, k, h.value)
        recompute()

    def refit(_):
        apply(None)
        status.content = "refitting..."
        state["dec"], state["rows"] = pipeline.run()
        draw_shapes()
        recompute()

    b_apply.on_click(apply)
    b_refit.on_click(refit)

    recompute()
    draw_shapes()
    print("GUI: ready", flush=True)
    while True:
        time.sleep(3600)
