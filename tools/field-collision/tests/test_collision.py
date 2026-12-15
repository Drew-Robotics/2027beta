import sys
import unittest
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import collision as C  # noqa: E402

CARPET = C.Carpet(8.27, 4.03)


def node(path, name, lo, hi, parent=None, children=(), geom="g"):
    return C.Node(path=path, name=name, parent=parent, children=list(children), geom=geom, lo=np.array(lo, float), hi=np.array(hi, float))


class Rules(unittest.TestCase):
    def setUp(self):
        self.th = C.Thresholds()

    def rule(self, n):
        return C.auto_rule(n, CARPET, self.th)[0]

    def test_a_fastener_is_ignored_by_name(self):
        self.assertEqual(C.IGNORE, self.rule(node("a", "Hex bolt 1/4-20", [0, 0, 0], [0.5, 0.5, 0.5])))

    def test_an_assembly_named_like_a_fastener_is_not(self):
        n = node("a", "Hub Side Panel Plastic and Vinyl", [0, 0, 0], [1, 1, 1], children=["b"], geom=None)
        self.assertNotEqual(C.IGNORE, self.rule(n))

    def test_a_part_off_the_carpet_is_ignored(self):
        self.assertEqual(C.IGNORE, self.rule(node("a", "FE-1 Table", [9, 0, 0], [10, 1, 1])))

    def test_a_tiny_part_is_ignored(self):
        self.assertEqual(C.IGNORE, self.rule(node("a", "thing", [0, 0, 0.3], [0.03, 0.03, 0.33])))

    def test_a_large_part_on_the_floor_is_kept(self):
        self.assertEqual(C.KEEP, self.rule(node("a", "thing", [0, 0, 0], [1, 1, 0.2])))

    def test_a_field_element_is_kept_by_name(self):
        self.assertEqual(C.KEEP, self.rule(node("a", "FE-00123 bracket", [0, 0, 0.5], [0.2, 0.2, 0.7])))

    def test_anything_else_is_unsure(self):
        self.assertEqual(C.UNSURE, self.rule(node("a", "bracket", [0, 0, 0.5], [0.2, 0.2, 0.7])))


class Resolve(unittest.TestCase):
    def tree(self):
        return {
            "root": node("root", "Field", [0, 0, 0], [1, 1, 1], children=["asm"], geom=None),
            "asm": node("asm", "bracket assembly", [0, 0, 0.5], [0.2, 0.2, 0.7], parent="root", children=["p1", "p2"], geom=None),
            "p1": node("p1", "plate", [0, 0, 0.5], [0.2, 0.2, 0.7], parent="asm"),
            "p2": node("p2", "plate", [0, 0, 0.5], [0.2, 0.2, 0.7], parent="asm"),
        }

    def test_a_hand_mark_is_inherited(self):
        nodes = self.tree()
        d = C.resolve(nodes, "root", {"asm": C.IGNORE}, CARPET, C.Thresholds())
        self.assertEqual(C.IGNORE, d["p1"][0])
        self.assertEqual([], C.kept_bodies(nodes, d))

    def test_a_childs_own_mark_overrides_its_parents(self):
        d = C.resolve(self.tree(), "root", {"asm": C.IGNORE, "p2": C.KEEP}, CARPET, C.Thresholds())
        self.assertEqual(C.KEEP, d["p2"][0])

    def test_unsure_is_kept_and_asked_about_once_per_subtree(self):
        nodes = self.tree()
        d = C.resolve(nodes, "root", {}, CARPET, C.Thresholds())
        self.assertEqual(["p1", "p2"], sorted(C.kept_bodies(nodes, d)))
        self.assertEqual(["asm"], C.unsure_roots(nodes, d, "root"))


class Walls(unittest.TestCase):
    def test_the_inner_walls_are_found_past_the_parts_inside_them(self):
        def wall(x):
            return [[x, -4, 0.3], [x, 4, 0.3]]

        # Walls at x = -8 and 8.5, a hub face at 3 the casts must look past.
        segments = np.array([wall(-8.0), wall(8.5), wall(3.0)])
        lo, hi = C.measure_walls(segments, np.linspace(-3, 3, 7), axis=0)
        self.assertAlmostEqual(-8.0, lo)
        self.assertAlmostEqual(8.5, hi)

    def test_the_field_frame_centres_the_walls_and_puts_blue_at_plus_x(self):
        t = C.field_transform(-8.0, 8.5, -4.0, 4.2, 0.1, blue_x_sign=-1)
        p = trimesh.transform_points([[-8.0, -4.0, 0.1]], t)[0]
        np.testing.assert_allclose([8.25, 4.1, 0.0], p, atol=1e-9)


class Fitting(unittest.TestCase):
    def test_a_box_part_is_fitted_with_one_box_inside_the_tolerance(self):
        part = trimesh.creation.box(extents=[1.0, 0.4, 0.2])
        shapes, over, gap, kind = C.fit_shapes(part, C.Thresholds())
        self.assertEqual("box", kind)
        self.assertLessEqual(max(over, gap), 0.002)
        np.testing.assert_allclose(sorted(shapes[0]["size"]), [0.2, 0.4, 1.0], atol=1e-6)

    def test_a_tube_is_fitted_with_a_cylinder(self):
        part = trimesh.creation.cylinder(radius=0.1, height=1.0, sections=64)
        _, over, gap, kind = C.fit_shapes(part, C.Thresholds())
        self.assertIn(kind, ("cylinder", "hull"))
        self.assertLessEqual(max(over, gap), C.Thresholds().tolerance_m)

    def test_an_l_bracket_is_worse_as_one_box_than_the_tolerance(self):
        a = trimesh.creation.box(extents=[1.0, 0.1, 0.1])
        b = trimesh.creation.box(extents=[0.1, 1.0, 0.1])
        b.apply_translation([0.45, 0.45, 0])
        part = trimesh.util.concatenate([a, b])
        over, gap = C.shape_error(part, [{"type": "box", "T": np.eye(4).tolist(), "size": [1.0, 1.0, 0.1]}])
        self.assertGreater(max(over, gap), 0.3)

    def test_error_below_the_floor_does_not_count(self):
        part = trimesh.creation.box(extents=[1.0, 1.0, 0.2])
        t = np.eye(4)
        t[2, 3] = -0.15
        too_deep = {"type": "box", "T": t.tolist(), "size": [1.0, 1.0, 0.5]}
        floor = (np.array([0, 0, 0.1]), np.array([0.0, 0, 1]))
        over, gap = C.shape_error(part, [too_deep], floor=floor)
        self.assertLess(max(over, gap), 0.002)


class Covered(unittest.TestCase):
    def test_a_body_inside_a_bigger_one_is_dropped(self):
        big = [{"type": "box", "T": np.eye(4).tolist(), "size": [2.0, 2.0, 2.0]}]
        small_mesh = trimesh.creation.box(extents=[0.2, 0.2, 0.2])
        small = [{"type": "box", "T": np.eye(4).tolist(), "size": [0.2, 0.2, 0.2]}]
        kept, dropped = C.drop_covered(
            [("small", small, small_mesh.sample(200, seed=0)), ("big", big, C.shape_mesh(big[0]).sample(200, seed=0))], 0.02
        )
        self.assertEqual(["big"], kept)
        self.assertEqual({"small": "big"}, dropped)


class Groups(unittest.TestCase):
    def test_the_highest_assembly_that_fits_is_one_group(self):
        nodes = {
            "root": node("root", "Field", [0, 0, 0], [10, 1, 1], children=["bump", "wall"], geom=None),
            "bump": node("bump", "Bump", [0, 0, 0], [1.8, 1, 0.2], parent="root", children=["s1", "s2"], geom=None),
            "s1": node("s1", "sheet", [0, 0, 0], [0.9, 1, 0.2], parent="bump"),
            "s2": node("s2", "sheet", [0.9, 0, 0], [1.8, 1, 0.2], parent="bump"),
            "wall": node("wall", "Wall", [0, 0, 0], [10, 0.1, 1], parent="root", children=["w1", "w2"], geom=None),
            "w1": node("w1", "panel", [0, 0, 0], [5, 0.1, 1], parent="wall"),
            "w2": node("w2", "panel", [5, 0, 0], [10, 0.1, 1], parent="wall"),
        }
        groups = C.choose_groups(nodes, "root", ["s1", "s2", "w1", "w2"], C.Thresholds())
        self.assertEqual({"bump": ["s1", "s2"]}, {k: sorted(v) for k, v in groups.items()})


class Output(unittest.TestCase):
    def test_a_box_is_written_as_position_quaternion_and_size(self):
        t = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])
        t[:3, 3] = [1, 2, 3]
        o = C.to_output({"type": "box", "T": t.tolist(), "size": [1, 2, 3]}, "src")
        self.assertEqual([1, 2, 3], o["position"])
        np.testing.assert_allclose([np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)], o["quaternion_wxyz"], atol=1e-6)
        self.assertEqual("src", o["source"])

    def test_the_floor_top_is_at_zero(self):
        m = C.shape_mesh(C.floor_shape(16.5, 8.0))
        self.assertAlmostEqual(0.0, m.bounds[1][2])
        self.assertGreater(m.extents[0], 16.5)


if __name__ == "__main__":
    unittest.main()
