import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import camera_view  # noqa: E402
import vision  # noqa: E402
from wpilog import CAMERAS, SIM_VISION, Writer  # noqa: E402

LEVEL = (1.0, 0.0, 0.0, 0.0)
TURNED = (0.0, 0.0, 0.0, 1.0)  # half a turn about Z
CAMERA = (0.0, 0.0, 0.5) + LEVEL  # at the origin, looking down +X


def tag(id_, x, y, z, q):
    w, qx, qy, qz = q
    rotation = {"quaternion": {"W": w, "X": qx, "Y": qy, "Z": qz}}
    return {"ID": id_, "pose": {"translation": {"x": x, "y": y, "z": z}, "rotation": rotation}}


# Tags 1 and 2 face the camera from 3 m, and a wall stands between it and tag 1. Tag 3 is behind
# the camera, and tag 4 faces away from it.
TAGS = [
    tag(1, 3.0, 0.5, 0.5, TURNED),
    tag(2, 3.0, -0.5, 0.5, TURNED),
    tag(3, -2.0, 0.0, 0.5, LEVEL),
    tag(4, 3.0, -1.2, 0.5, LEVEL),
]
WALL = {"type": "box", "source": "Wall", "position": [1.5, 0.5, 0.5]}
WALL |= {"quaternion_wxyz": [1, 0, 0, 0], "size": [0.1, 0.4, 0.4]}


class CameraView(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.collision = self.tmp / "collision.json"
        self.collision.write_text(json.dumps({"shapes": [WALL]}))
        self.layout = self.tmp / "layout.json"
        self.layout.write_text(json.dumps({"field-tags": TAGS}))
        self.out = self.tmp / "view.png"

    def render(self, w, **kwargs):
        log = vision.VisionLog.read(w.save(self.tmp / "t.wpilog"))
        return camera_view.render(
            log, "front", 1.2, self.out, self.collision, layout=self.layout, **kwargs
        )

    def sim_log(self):
        w = Writer()
        w.pose(vision.TRUE_POSE, 0.0, (0.0, 0.0, 0.0) + LEVEL)
        w.pose(SIM_VISION + "front/TruePose", 0.0, CAMERA)
        w.ints(SIM_VISION + "front/Resolution", 0.0, [1280, 800])
        w.double(SIM_VISION + "front/DiagonalFov", 0.0, 70.0)
        w.sighting("front", 1.0, visible=[2], hidden={1: "Wall"})
        w.result("front", 1.005, ids=[2], capture_seconds=0.97)
        return w

    def test_a_tag_behind_a_part_is_hidden_by_it(self):
        view = self.render(self.sim_log())
        self.assertEqual("hidden", view.tags[1].status)
        self.assertEqual(["Wall"], view.tags[1].blockers)

    def test_a_clear_tag_the_camera_reported_is_visible_and_reported(self):
        view = self.render(self.sim_log())
        self.assertEqual("visible", view.tags[2].status)
        self.assertTrue(view.tags[2].reported)
        self.assertFalse(view.tags[1].reported)

    def test_tags_out_of_view_say_why(self):
        view = self.render(self.sim_log())
        self.assertEqual("behind the camera", view.tags[3].status)
        self.assertEqual("facing away", view.tags[4].status)

    def test_the_view_is_from_where_the_camera_was_at_capture(self):
        w = self.sim_log()
        w.pose(SIM_VISION + "front/TruePose", 0.97, CAMERA)
        w.pose(SIM_VISION + "front/TruePose", 1.0, (5.0, 0.0, 0.5) + LEVEL)
        view = self.render(w)
        self.assertAlmostEqual(0.97, view.capture_seconds)
        self.assertEqual(CAMERA, view.camera_pose)

    # As VisionSim does, along the twist between the loops either side of the capture, which for a
    # quarter turn while moving 1 m forward and 1 m left is a quarter circle.
    def test_the_capture_pose_is_interpolated_between_loops_like_the_sim(self):
        w = self.sim_log()
        eighth = (math.cos(math.pi / 8), 0.0, 0.0, math.sin(math.pi / 8))
        quarter = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        w.pose(SIM_VISION + "front/TruePose", 0.92, CAMERA)
        w.pose(SIM_VISION + "front/TruePose", 1.02, (1.0, 1.0, 0.5) + quarter)
        view = self.render(w)
        half = math.sqrt(0.5)
        for got, want in zip(view.camera_pose, (half, 1 - half, 0.5) + eighth):
            self.assertAlmostEqual(want, got)

    def test_the_render_agrees_with_the_logged_sighting(self):
        self.assertEqual([], self.render(self.sim_log()).disagreements)

    def test_a_render_that_contradicts_the_log_says_so(self):
        w = self.sim_log()
        w.sighting("front", 1.1, visible=[1, 2], hidden={})
        w.result("front", 1.105, ids=[2], capture_seconds=1.07)
        self.assertEqual([1], [d.id for d in self.render(w).disagreements])

    def test_the_depth_image_sees_the_wall(self):
        view = self.render(self.sim_log())
        u, v = view.project((1.45, 0.5, 0.5))
        self.assertAlmostEqual(math.hypot(1.45, 0.5), view.depth[round(v)][round(u)], delta=0.05)
        self.assertEqual(math.inf, view.depth[0][0])

    def test_it_writes_an_image_with_the_tag_outlines(self):
        view = self.render(self.sim_log())
        image = Image.open(self.out).convert("RGB")
        self.assertGreater(image.width, view.width)
        colours = {c for _, c in image.getcolors(maxcolors=1 << 20)}
        self.assertIn(camera_view.VISIBLE, colours)
        self.assertIn(camera_view.HIDDEN, colours)

    def test_the_sim_uses_the_true_camera_pose_and_its_properties(self):
        view = self.render(self.sim_log())
        self.assertEqual("true", view.pose_source)
        self.assertEqual("sim properties", view.intrinsics_source)

    def test_a_match_log_uses_the_estimate_and_the_logged_intrinsics(self):
        w = Writer()
        w.pose(vision.ESTIMATED_POSE, 0.0, (0.0, 0.0, 0.0) + LEVEL)
        w.transform(CAMERAS + "front/RobotToCamera", 0.0, (0.0, 0.0, 0.5) + LEVEL)
        w.doubles(CAMERAS + "front/Intrinsics", 0.0, [900, 0, 639.5, 0, 900, 399.5, 0, 0, 1])
        w.result("front", 1.005, ids=[2], capture_seconds=0.97)
        view = self.render(w)
        self.assertEqual("estimate", view.pose_source)
        self.assertEqual("logged intrinsics", view.intrinsics_source)
        self.assertEqual("hidden", view.tags[1].status)
        self.assertIsNone(view.tags[1].logged)

    def test_the_camera_pose_composes_the_estimate_with_robot_to_camera(self):
        w = Writer()
        # Facing +Y, with the camera 1 m ahead of the robot's centre.
        quarter = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        w.pose(vision.ESTIMATED_POSE, 0.0, (2.0, 0.0, 0.0) + quarter)
        w.transform(CAMERAS + "front/RobotToCamera", 0.0, (1.0, 0.0, 0.5) + LEVEL)
        w.result("front", 1.005, ids=[], capture_seconds=0.97)
        view = self.render(w)
        for got, want in zip(view.camera_pose[:3], (2.0, 1.0, 0.5)):
            self.assertAlmostEqual(want, got)

    def test_no_intrinsics_falls_back_to_the_placeholder_and_says_so(self):
        w = Writer()
        w.pose(vision.ESTIMATED_POSE, 0.0, (0.0, 0.0, 0.0) + LEVEL)
        w.transform(CAMERAS + "front/RobotToCamera", 0.0, (0.0, 0.0, 0.5) + LEVEL)
        self.assertEqual("placeholder 1280x800, 70 deg", self.render(w).intrinsics_source)

    def test_no_camera_pose_is_unavailable(self):
        w = Writer()
        w.result("front", 1.005, ids=[], capture_seconds=0.97)
        with self.assertRaisesRegex(LookupError, "unavailable"):
            self.render(w)


if __name__ == "__main__":
    unittest.main()
