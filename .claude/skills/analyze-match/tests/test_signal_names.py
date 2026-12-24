import re
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import checks  # noqa: E402
import vision  # noqa: E402

JAVA = HERE.parents[3] / "src" / "main" / "java"

CAMERA_LEAVES = ["Result", "Measurement", "Timestamp", "StdDevs", "Accepted", "Reason"]
CAMERA_LEAVES += ["AverageTagDistance", "TagCount", "RobotToCamera", "Intrinsics"]
SIM_LEAVES = ["TruePose", "VisibleTags", "HiddenTags", "HiddenBy", "Resolution", "DiagonalFov"]


# A renamed signal reads here as one that was never logged, so every name the skill's code reads
# must still be one the robot code writes.
class SignalNames(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = "\n".join(p.read_text() for p in JAVA.rglob("*.java"))
        cls.source = source
        cls.written = set(re.findall(r'(?:log|getTable)\(\s*"/?([^"]+)"', source))

    def assertWritten(self, path):
        segments = path.removeprefix("/Telemetry/").split("/")
        missing = [s for s in segments if s not in self.written]
        self.assertEqual([], missing, f"{path}: no log or getTable writes {missing}")

    def test_the_poses(self):
        for path in (vision.TRUE_POSE, vision.ESTIMATED_POSE, vision.ODOMETRY_ONLY_POSE):
            self.assertWritten(path)

    def test_the_per_camera_signals(self):
        for leaf in CAMERA_LEAVES:
            self.assertWritten(vision.CAMERAS.rstrip("/") + "/" + leaf)

    def test_the_sim_camera_signals(self):
        for leaf in SIM_LEAVES:
            self.assertWritten(vision.SIM_VISION.rstrip("/") + "/" + leaf)

    def test_the_failure_checks(self):
        for path in [checks.TRUE_POSE, *checks.WANTED]:
            # The Driver Station writes its own entries; a wildcard is a camera's name.
            if path.startswith("/Telemetry/"):
                corner = next((c for c in checks.CORNERS if f"/{c}/" in path), "*")
                self.assertWritten(path.replace(f"/{corner}/", "/"))

    # A module's table is named by a variable, so its name is only a literal somewhere.
    def test_the_module_names(self):
        for corner in checks.CORNERS:
            self.assertIn(f'"{corner}"', self.source)


if __name__ == "__main__":
    unittest.main()
