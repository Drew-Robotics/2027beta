import json
import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import field_plot  # noqa: E402
import vision  # noqa: E402
from wpilog import CAMERAS, Writer  # noqa: E402

GREEN, ORANGE, BLUE = field_plot.TRUE, field_plot.ODOMETRY, field_plot.ESTIMATE


def pose(x, y):
    return (x, y, 0.0, 1.0, 0.0, 0.0, 0.0)


def measurement(w, t, x, y, accepted, reason=""):
    cam = CAMERAS + "front/"
    w.pose(cam + "Measurement", t, pose(x, y))
    w.double(cam + "Timestamp", t, t)
    w.doubles(cam + "StdDevs", t, [0.2, 0.2, 0.4, 0.5])
    w.boolean(cam + "Accepted", t, accepted)
    w.string(cam + "Reason", t, reason)


class FieldPlot(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        # One box, 1 m square, centred at (5, 3).
        self.collision = self.tmp / "collision.json"
        box = {"type": "box", "source": "Crate", "position": [5, 3, 0.5]}
        box |= {"quaternion_wxyz": [1, 0, 0, 0], "size": [1, 1, 1]}
        self.collision.write_text(json.dumps({"shapes": [box]}))

    def plot(self, w, **kwargs):
        log = vision.VisionLog.read(w.save(self.tmp / "t.wpilog"))
        out = self.tmp / "plot.png"
        plot = field_plot.plot(log, out, self.collision, **kwargs)
        return plot, Image.open(out).convert("RGB")

    def colour(self, plot, image, x, y):
        return image.getpixel(tuple(round(c) for c in plot.pixel(x, y)))

    def sim_run(self):
        w = Writer()
        for i in range(5):
            w.pose(vision.TRUE_POSE, i * 0.1, pose(-6 + i, -2.0))
            w.pose(vision.ODOMETRY_ONLY_POSE, i * 0.1, pose(-6 + i, 0.0))
            w.pose(vision.ESTIMATED_POSE, i * 0.1, pose(-6 + i, 2.0))
        measurement(w, 0.2, -2.0, -3.0, True)
        measurement(w, 0.3, 2.0, -3.0, False, "Spinning")
        return w

    def test_each_track_is_drawn_in_its_colour(self):
        plot, image = self.plot(self.sim_run())
        self.assertEqual(GREEN, self.colour(plot, image, -4.5, -2.0))
        self.assertEqual(ORANGE, self.colour(plot, image, -4.5, 0.0))
        self.assertEqual(BLUE, self.colour(plot, image, -4.5, 2.0))

    def test_measurements_are_marked_accepted_or_rejected(self):
        plot, image = self.plot(self.sim_run())
        self.assertEqual(field_plot.ACCEPTED, self.colour(plot, image, -2.0, -3.0))
        self.assertEqual(field_plot.REJECTED, self.colour(plot, image, 2.0, -3.0))
        self.assertEqual({"accepted": 1, "rejected": 1}, plot.measurements)

    def test_the_collision_model_is_drawn_from_above(self):
        plot, image = self.plot(self.sim_run())
        self.assertEqual(field_plot.FIELD, self.colour(plot, image, 5.0, 3.0))
        self.assertEqual(field_plot.BACKGROUND, self.colour(plot, image, 5.0, 1.0))

    def test_a_window_draws_only_its_samples(self):
        plot, image = self.plot(self.sim_run(), start=0.25, end=1.0)
        self.assertEqual(field_plot.BACKGROUND, self.colour(plot, image, -5.5, -2.0))
        self.assertEqual(GREEN, self.colour(plot, image, -2.5, -2.0))
        self.assertEqual({"accepted": 0, "rejected": 1}, plot.measurements)

    def test_a_match_log_says_the_true_pose_is_unavailable(self):
        w = Writer()
        w.pose(vision.ESTIMATED_POSE, 0.0, pose(0, 0))
        w.pose(vision.ESTIMATED_POSE, 0.1, pose(1, 0))
        plot, image = self.plot(w)
        self.assertIn(vision.TRUE_POSE, plot.unavailable)
        self.assertEqual(BLUE, self.colour(plot, image, 0.5, 0.0))


if __name__ == "__main__":
    unittest.main()
