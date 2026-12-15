import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import vision  # noqa: E402
from wpilog import CAMERAS, Writer  # noqa: E402

PANEL = "GE-26306: Hub Rear Panel, Bottom_1"
ORIGIN = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)


def read(writer):
    tmp = tempfile.mkdtemp()
    return vision.VisionLog.read(writer.save(Path(tmp) / "test.wpilog"))


def sim_frame():
    w = Writer()
    w.pose("/Telemetry/Sim/TruePose", 0.0, ORIGIN)
    # Loop N processes the frame, loop N+1 reads its result.
    w.sighting("front", 1.000, visible=[3, 4, 13], hidden={15: PANEL})
    w.result("front", 1.005, ids=[3, 4], capture_seconds=0.97)
    return w


class WhyNotSeen(unittest.TestCase):
    def test_a_reported_tag_was_seen(self):
        self.assertTrue(read(sim_frame()).why_not_seen("front", 3, 1.2).startswith("reported"))

    def test_a_hidden_tag_names_the_part_that_hid_it(self):
        answer = read(sim_frame()).why_not_seen("front", 15, 1.2)
        self.assertTrue(answer.startswith("hidden"), answer)
        self.assertIn(PANEL, answer)

    def test_a_visible_tag_missing_from_the_result_was_dropped_by_photonlib(self):
        answer = read(sim_frame()).why_not_seen("front", 13, 1.2)
        self.assertTrue(answer.startswith("dropped"), answer)

    def test_a_tag_neither_visible_nor_hidden_was_out_of_view(self):
        answer = read(sim_frame()).why_not_seen("front", 20, 1.2)
        self.assertTrue(answer.startswith("out of view"), answer)

    def test_a_match_log_says_why_is_unavailable_not_clear(self):
        w = Writer()
        w.result("front", 1.005, ids=[3, 4], capture_seconds=0.97)
        answer = read(w).why_not_seen("front", 15, 1.2)
        self.assertTrue(answer.startswith("unavailable"), answer)

    def test_a_camera_with_no_results_is_unavailable(self):
        answer = read(sim_frame()).why_not_seen("back", 15, 1.2)
        self.assertTrue(answer.startswith("unavailable"), answer)

    def test_the_frame_is_the_last_result_before_the_time(self):
        w = sim_frame()
        w.sighting("front", 2.000, visible=[15], hidden={})
        w.result("front", 2.005, ids=[15], capture_seconds=1.97)
        log = read(w)
        self.assertTrue(log.why_not_seen("front", 15, 1.9).startswith("hidden"))
        self.assertTrue(log.why_not_seen("front", 15, 2.1).startswith("reported"))


class Measurements(unittest.TestCase):
    def test_each_carries_its_verdict_and_reason(self):
        w = Writer()
        cam = CAMERAS + "front/"
        for t, x, accepted, reason in ((1.0, 1.0, True, ""), (2.0, 2.0, False, "Spinning")):
            w.pose(cam + "Measurement", t, (x, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0))
            w.double(cam + "Timestamp", t, t - 0.03)
            w.doubles(cam + "StdDevs", t, [0.2, 0.2, 0.4, 0.5])
            w.boolean(cam + "Accepted", t, accepted)
            w.string(cam + "Reason", t, reason)
        got = read(w).measurements("front")
        self.assertEqual([1.0, 2.0], [m.pose[0] for m in got])
        self.assertEqual([True, False], [m.accepted for m in got])
        self.assertEqual("Spinning", got[1].reason)
        self.assertAlmostEqual(1.97, got[1].capture_seconds)

    # A single-tag frame with no heading to solve with has a verdict but no pose.
    def test_a_verdict_without_a_pose_does_not_shift_the_columns(self):
        w = Writer()
        cam = CAMERAS + "front/"
        for t, x, reason in ((1.0, 1.0, ""), (1.5, None, "NoHeadingHistory"), (2.0, 2.0, "")):
            if x is not None:
                w.pose(cam + "Measurement", t, (x, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0))
                w.double(cam + "Timestamp", t, t - 0.03)
            w.doubles(cam + "StdDevs", t, [x or 9.0, 0.2, 0.4, 0.5])
            w.boolean(cam + "Accepted", t, reason == "")
            w.string(cam + "Reason", t, reason)
        got = read(w).measurements("front")
        self.assertEqual([1.0, 2.0], [m.pose[0] for m in got])
        self.assertEqual([1.0, 2.0], [m.std_devs[0] for m in got])


class Tracks(unittest.TestCase):
    def test_a_track_is_its_xy_in_order(self):
        w = Writer()
        w.pose(vision.TRUE_POSE, 0.0, ORIGIN)
        w.pose(vision.TRUE_POSE, 0.5, (1.0, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0))
        self.assertEqual(
            [(0.0, 0.0), (1.0, 2.0)], [p[:2] for _, p in read(w).samples(vision.TRUE_POSE)]
        )

    def test_a_match_log_has_no_true_pose(self):
        w = Writer()
        w.pose(vision.ESTIMATED_POSE, 0.0, ORIGIN)
        log = read(w)
        self.assertFalse(log.is_sim)
        self.assertEqual([], log.samples(vision.TRUE_POSE))


if __name__ == "__main__":
    unittest.main()
