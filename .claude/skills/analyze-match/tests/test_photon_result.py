import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import photon_result  # noqa: E402

# One front-camera frame from a sim log of SweepLeftAuto. The sim logged VisibleTags [3, 4, 13, 14]
# for it, and wrote the record at 546983237859000 ns.
FRAME = bytes.fromhex((HERE / "fixtures" / "front-result.hex").read_text().strip())
LOGGED_AT = 546983237859000


class DecodeAFrame(unittest.TestCase):
    def setUp(self):
        self.result = photon_result.decode(FRAME)

    def test_it_reports_the_tags_the_sim_saw(self):
        self.assertEqual({3, 4, 13, 14}, {t.fiducial_id for t in self.result.targets})

    def test_multi_tag_used_every_tag(self):
        self.assertEqual([3, 4, 13, 14], sorted(self.result.multi_tag_ids))

    def test_capture_is_a_latency_before_the_record_on_the_same_clock(self):
        latency = LOGGED_AT - self.result.capture_timestamp_nanos
        self.assertGreater(latency, 5e6)
        self.assertLess(latency, 100e6)

    def test_each_target_carries_four_detected_corners_in_pixels(self):
        for t in self.result.targets:
            self.assertEqual(4, len(t.detected_corners))
            for x, y in t.detected_corners:
                self.assertTrue(0 <= x < 1280 and 0 <= y < 800, (x, y))

    def test_the_multi_tag_pose_is_a_unit_quaternion(self):
        q = self.result.multi_tag_field_to_camera[3:]
        self.assertAlmostEqual(1.0, sum(c * c for c in q), places=6)


class ProtoDefaults(unittest.TestCase):
    def test_an_empty_frame_has_no_targets(self):
        result = photon_result.decode(b"")
        self.assertEqual([], result.targets)
        self.assertIsNone(result.multi_tag_field_to_camera)

    def test_a_negative_id_survives_its_ten_byte_varint(self):
        # target { fiducial_id: -1 }
        target = bytes([0x28]) + bytes([0xFF] * 9 + [0x01])
        frame = bytes([0x12, len(target)]) + target
        self.assertEqual(-1, photon_result.decode(frame).targets[0].fiducial_id)


if __name__ == "__main__":
    unittest.main()
