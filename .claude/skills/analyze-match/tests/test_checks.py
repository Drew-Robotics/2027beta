import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import checks  # noqa: E402
from wpilog import Writer  # noqa: E402

ROBOT = "/Telemetry/Robot/"
CAN = ROBOT + "Can/Bus0/"
MODULES = "/Telemetry/Drive/Modules/"
CORNERS = ("FrontLeft", "FrontRight", "BackLeft", "BackRight")
FAULT_WORDS = ("DriveFaults", "SteerFaults", "SteerStickyWarnings")
FOLLOWING = "/Telemetry/Drive/Following/"
CAMERA = "/Telemetry/Vision/Cameras/front/"


# A ten-second robot log, enabled from 1 s to 9 s, on which every check is clear.
def healthy():
    w = Writer()
    w.enabled(0.0, False)
    w.enabled(1.0, True)
    w.enabled(9.0, False)
    w.boolean(ROBOT + "BrownedOut", 0.0, False)
    w.double(ROBOT + "BatteryVoltage", 0.0, 12.4)
    w.double(ROBOT + "LoopDelta", 0.0, 0.005)
    for counter in ("BusOff", "TxFull", "ReceiveErrors", "TransmitErrors"):
        w.integer(CAN + counter, 0.0, 0)
    for corner in CORNERS:
        for word in FAULT_WORDS:
            w.integer(f"{MODULES}{corner}/{word}", 0.0, 0)
        w.integer(f"{MODULES}{corner}/SteerSeeds", 0.0, 1)
        w.boolean(f"{MODULES}{corner}/SteerSeedAmbiguous", 0.0, False)
        for motor in ("DriveTemp", "SteerTemp"):
            w.double(f"{MODULES}{corner}/{motor}", 0.0, 310.0)
    w.booleans("/Telemetry/Drive/Odometry/ModuleSlipDetected", 0.0, [False] * 4)
    for i in range(40):
        w.boolean(CAMERA + "Accepted", 2.0 + i * 0.1, True)
        w.string(CAMERA + "Reason", 2.0 + i * 0.1, "")
    w.boolean(FOLLOWING + "TimedOut", 2.0, False)
    w.double(FOLLOWING + "CrossTrackError", 2.0, 0.02)
    w.boolean("/Telemetry/Drive/DriveToPose/TimedOut", 2.0, False)
    w.double(ROBOT + "BatteryVoltage", 10.0, 12.5)
    return w


def save(writer, name="test.wpilog"):
    return writer.save(Path(tempfile.mkdtemp()) / name)


def results(writer):
    return {r.check: r for r in checks.run(save(writer))}


class Checks(unittest.TestCase):
    def assertFinds(self, check, writer, seconds, signal):
        result = results(writer)[check]
        self.assertEqual("finding", result.status, result)
        self.assertAlmostEqual(seconds, result.findings[0].seconds, places=3)
        self.assertTrue(result.findings[0].signal.endswith(signal), result.findings[0])

    def test_a_healthy_log_is_clear_everywhere(self):
        for result in results(healthy()).values():
            self.assertEqual("clear", result.status, result)

    def test_an_empty_log_is_unavailable_everywhere(self):
        for result in results(Writer()).values():
            self.assertEqual("unavailable", result.status, result)

    def test_a_brownout(self):
        w = healthy()
        w.boolean(ROBOT + "BrownedOut", 4.0, True)
        self.assertFinds("brownout", w, 4.0, "BrownedOut")

    def test_a_low_battery_reports_the_lowest_sample(self):
        w = healthy()
        w.double(ROBOT + "BatteryVoltage", 4.0, 6.5)
        w.double(ROBOT + "BatteryVoltage", 5.0, 5.9)
        self.assertFinds("low battery", w, 5.0, "BatteryVoltage")
        self.assertEqual(5.9, results(w)["low battery"].findings[0].value)

    def test_a_slow_loop_counts_only_while_enabled(self):
        w = healthy()
        w.double(ROBOT + "LoopDelta", 0.5, 0.4)
        self.assertEqual("clear", results(w)["slow loops"].status)
        w.double(ROBOT + "LoopDelta", 4.0, 0.04)
        self.assertFinds("slow loops", w, 4.0, "LoopDelta")

    def test_a_can_bus_off(self):
        w = healthy()
        w.integer(CAN + "BusOff", 4.0, 1)
        self.assertFinds("CAN errors", w, 4.0, "BusOff")

    def test_can_error_counters_below_the_warning_level_are_clear(self):
        w = healthy()
        w.integer(CAN + "ReceiveErrors", 4.0, 95)
        self.assertEqual("clear", results(w)["CAN errors"].status)
        w.integer(CAN + "ReceiveErrors", 5.0, 96)
        self.assertFinds("CAN errors", w, 5.0, "ReceiveErrors")

    def test_a_module_fault(self):
        w = healthy()
        w.integer(MODULES + "BackLeft/SteerFaults", 4.0, 8)
        self.assertFinds("module faults", w, 4.0, "BackLeft/SteerFaults")

    # Reseeding is routine while disabled; enabled, it only follows a SPARK reset.
    def test_a_steer_reseed_counts_only_while_enabled(self):
        w = healthy()
        w.integer(MODULES + "FrontLeft/SteerSeeds", 0.5, 2)
        self.assertEqual("clear", results(w)["steer controller reset"].status)
        w.integer(MODULES + "FrontLeft/SteerSeeds", 4.0, 3)
        self.assertFinds("steer controller reset", w, 4.0, "FrontLeft/SteerSeeds")

    def test_an_ambiguous_seed_held_into_enable_is_found_at_the_enable(self):
        w = healthy()
        w.boolean(MODULES + "FrontLeft/SteerSeedAmbiguous", 0.5, True)
        self.assertFinds("ambiguous steer angle", w, 1.0, "FrontLeft/SteerSeedAmbiguous")

    def test_an_ambiguous_seed_cleared_before_enable_is_clear(self):
        w = healthy()
        w.boolean(MODULES + "FrontLeft/SteerSeedAmbiguous", 0.5, True)
        w.boolean(MODULES + "FrontLeft/SteerSeedAmbiguous", 0.8, False)
        self.assertEqual("clear", results(w)["ambiguous steer angle"].status)

    def test_a_hot_motor(self):
        w = healthy()
        w.double(MODULES + "BackRight/DriveTemp", 6.0, 365.0)
        self.assertFinds("hot motors", w, 6.0, "BackRight/DriveTemp")

    def test_wheel_slip_is_judged_by_its_share_of_the_enabled_time(self):
        slip = "/Telemetry/Drive/Odometry/ModuleSlipDetected"
        w = healthy()
        w.booleans(slip, 4.0, [True, False, False, False])
        w.booleans(slip, 4.1, [False] * 4)
        self.assertEqual("clear", results(w)["wheel slip"].status)
        w.booleans(slip, 5.0, [False, True, False, False])
        w.booleans(slip, 7.0, [False] * 4)
        self.assertFinds("wheel slip", w, 5.0, "ModuleSlipDetected")

    def test_a_camera_whose_frames_are_mostly_rejected_names_the_reason(self):
        w = healthy()
        for i in range(60):
            w.boolean(CAMERA + "Accepted", 6.1 + i * 0.01, False)
            w.string(CAMERA + "Reason", 6.1 + i * 0.01, "TagsTooFar")
        self.assertFinds("rejected vision", w, 6.1, "front/Accepted")
        self.assertIn("TagsTooFar", results(w)["rejected vision"].findings[0].detail)

    def test_a_path_that_timed_out(self):
        w = healthy()
        w.boolean(FOLLOWING + "TimedOut", 6.0, True)
        self.assertFinds("path following", w, 6.0, "Following/TimedOut")

    def test_a_path_error_to_either_side(self):
        w = healthy()
        w.double(FOLLOWING + "CrossTrackError", 6.0, -0.5)
        self.assertFinds("path following", w, 6.0, "CrossTrackError")

    def test_a_drive_to_pose_that_timed_out(self):
        w = healthy()
        w.boolean("/Telemetry/Drive/DriveToPose/TimedOut", 6.0, True)
        self.assertFinds("drive to pose", w, 6.0, "DriveToPose/TimedOut")


class Unavailable(unittest.TestCase):
    def test_one_missing_module_is_not_clear(self):
        w = Writer()
        for corner in CORNERS[:3]:
            for word in FAULT_WORDS:
                w.integer(f"{MODULES}{corner}/{word}", 0.0, 0)
        result = results(w)["module faults"]
        self.assertEqual("unavailable", result.status)
        self.assertIn("BackRight/DriveFaults", " ".join(result.missing))

    def test_a_finding_still_names_what_was_missing(self):
        w = Writer()
        w.integer(CAN + "BusOff", 0.0, 0)
        w.integer(CAN + "BusOff", 1.0, 1)
        result = results(w)["CAN errors"]
        self.assertEqual("finding", result.status)
        self.assertIn("TxFull", " ".join(result.missing))

    def test_a_robot_never_enabled_is_not_clear(self):
        w = Writer()
        w.enabled(0.0, False)
        w.double(ROBOT + "LoopDelta", 0.0, 0.005)
        self.assertEqual("unavailable", results(w)["slow loops"].status)

    def test_a_sim_log_is_known_by_its_true_pose_whatever_its_type(self):
        w = healthy()
        w.write("/Telemetry/Sim/TruePose", "struct:Pose2d", 0.0, bytes(24))
        self.assertEqual("unavailable", results(w)["CAN errors"].status)

    def test_the_sim_does_not_model_what_only_hardware_raises(self):
        w = healthy()
        w.pose("/Telemetry/Sim/TruePose", 0.0, (0, 0, 0, 1, 0, 0, 0))
        found = results(w)
        unmodelled = ("brownout", "CAN errors", "steer controller reset", "module faults")
        for check in (*unmodelled, "hot motors"):
            self.assertEqual("unavailable", found[check].status, check)
        self.assertEqual("clear", found["low battery"].status)


class CommandLine(unittest.TestCase):
    def report(self, *args):
        script = str(HERE.parent / "checks.py")
        done = subprocess.run([sys.executable, "-I", script, *map(str, args)], capture_output=True)
        self.assertEqual(0, done.returncode, done.stderr.decode())
        return done.stdout.decode()

    def test_a_folder_is_ranked_worst_first_across_its_logs(self):
        folder = Path(tempfile.mkdtemp())
        slip = healthy()
        slip.boolean(FOLLOWING + "TimedOut", 6.0, True)
        slip.save(folder / "a.wpilog")
        (folder / "deeper").mkdir()
        brownout = healthy()
        brownout.boolean(ROBOT + "BrownedOut", 4.0, True)
        brownout.save(folder / "deeper" / "b.wpilog")
        out = self.report(folder)
        self.assertLess(out.index("brownout"), out.index("path following"), out)
        self.assertIn("b.wpilog", out)

    def test_one_problem_on_four_modules_is_one_finding(self):
        w = healthy()
        for corner in CORNERS:
            w.integer(f"{MODULES}{corner}/DriveFaults", 4.0, 2)
        out = self.report(save(w))
        self.assertTrue(out.startswith("1 finding"), out)
        for corner in CORNERS:
            self.assertIn(f"{corner}/DriveFaults", out)

    # A robot switched off mid-write leaves half a record at the end.
    def test_a_torn_log_is_read_up_to_the_tear(self):
        w = healthy()
        w.boolean(ROBOT + "BrownedOut", 4.0, True)
        path = save(w)
        path.write_bytes(path.read_bytes() + b"\x7f\x01\x00")
        self.assertIn("brownout", self.report(path))

    def test_a_file_that_is_not_a_log_is_named_not_skipped(self):
        path = Path(tempfile.mkdtemp()) / "empty.wpilog"
        path.write_bytes(b"")
        self.assertIn("unreadable", self.report(path))


if __name__ == "__main__":
    unittest.main()
