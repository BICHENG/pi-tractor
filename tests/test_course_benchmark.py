from hashlib import sha256
from importlib.util import find_spec
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cvpilot"))
HAS_NUMPY = find_spec("numpy") is not None
if HAS_NUMPY:
    import numpy as np

    from course_benchmark import CourseBenchmark, EncoderCalibration, compare, evaluate, promote_profile, read_events


@unittest.skipUnless(HAS_NUMPY, "LiDAR run records require NumPy")
class CourseBenchmarkTest(unittest.TestCase):
    def test_report_recalculates_timing_and_distance_from_saved_events(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "course.npz"
            source.write_bytes(b"known starting map")
            run = CourseBenchmark(root / "runs", source, "segmented", execute=True)
            self.assertEqual(json.loads((run.directory / "summary.json").read_text())["status"], "incomplete")
            run.map.write_bytes(b"new checkpoint")
            run.emit("scan", frame={"sequence": 10, "scan_monotonic_ns": 1_000_000_000},
                     observed_ns=1_018_000_000, registration_started_ns=1_020_000_000,
                     registration_finished_ns=1_026_000_000, pose=[0, 0, 0], registration_residual_mm=7)
            run.emit("command", sequence=10, sent_ns=1_029_000_000, ack_ns=1_042_000_000,
                     target_cnt_s=530, accepted=True, request_steer=.12,
                     feedback={"drive_applied_output": "steer", "drive_applied_monotonic_ns": 1_036_000_000,
                               "steering": .119})
            run.emit("tracking", lateral_error_mm=12, heading_error_deg=3, speed_error_cnt_s=70)
            run.emit("scan", frame={"sequence": 11, "scan_monotonic_ns": 1_100_000_000},
                     observed_ns=1_130_000_000, registration_started_ns=1_132_000_000,
                     registration_finished_ns=1_140_000_000, pose=None, registration_residual_mm=None)
            run.emit("command", sequence=11, sent_ns=1_144_000_000, ack_ns=1_148_000_000,
                     target_cnt_s=530, accepted=False,
                     feedback={"drive_applied_output": "motor", "drive_applied_monotonic_ns": 1_103_000_000})
            run.emit("finish_confirmation", monotonic_ns=1_148_000_000)
            run.emit("brake", ack_ns=1_150_000_000, count=300)
            run.emit("parked", monotonic_ns=1_470_000_000, count=397)
            report = run.finish("lap_completed", parked=True, gates=[10, 10])
            self.assertEqual(report["source"], "field")
            self.assertTrue(report["recording_complete"])
            self.assertEqual(report["map_sha256"], sha256(source.read_bytes()).hexdigest())
            self.assertEqual((run.directory / "input-map.npz").read_bytes(), source.read_bytes())
            self.assertEqual(source.read_bytes(), b"known starting map")
            self.assertEqual(report["rejected_registrations"], 1)
            self.assertEqual(report["first_command_to_finish_confirmation_ms"], 119)
            self.assertEqual(report["metrics"]["scan_period_ms"]["p95"], 100)
            self.assertEqual(report["metrics"]["sweep_to_steer_write_ms"]["p95"], 36)
            self.assertIsNone(report["metrics"]["sweep_to_motor_write_ms"]["p95"])
            self.assertEqual(report["metrics"]["lateral_error_mm"]["p95"], 12)
            self.assertEqual(report["metrics"]["steering_readback_error_pct"]["p95"], .1)
            self.assertEqual(report["metrics"]["zero_ack_to_stop_mm"]["p95"], 20)
            self.assertEqual(evaluate(read_events(run.trace))["metrics"], report["metrics"])
            self.assertEqual(json.loads((run.directory / "summary.json").read_text()), report)

    def test_blocked_preflight_keeps_missing_actuation_measurements_empty(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            run = CourseBenchmark(root, root / "unmapped.npz", "rolling", execute=False)
            report = run.finish("blocked", reason="No verified departure")
            self.assertEqual(report["source"], "preflight")
            self.assertEqual(report["status"], "blocked")
            self.assertEqual(report["reason"], "No verified departure")
            self.assertIsNone(report["first_command_to_finish_confirmation_ms"])
            self.assertEqual(report["metrics"]["sweep_to_steer_write_ms"]["samples"], 0)

    def test_average_lap_speed_uses_encoder_counts_at_the_crossings(self):
        rows = [{"event": "scan", "frame": {"sequence": i, "scan_monotonic_ns": i * 100_000_000},
                 "chassis": {"count": i * 300}, "pose": None, "registration_residual_mm": None,
                 "observed_ns": i * 100_000_000, "registration_started_ns": i * 100_000_000,
                 "registration_finished_ns": i * 100_000_000} for i in range(1, 14)]
        rows.append({"event": "lap", "lap_ms": 1000, "crossing_monotonic_ns": 1_150_000_000})
        self.assertEqual(evaluate(rows)["lap_average_cnt_s"], [3000])

    @unittest.skipUnless(find_spec("cv2") is not None, "Turn geometry requires OpenCV")
    def test_corner_response_compares_observed_yaw_with_steering_and_travel(self):
        rows = []
        for sequence in range(6):
            stamp = sequence * 100_000_000
            rows.append({"event": "scan", "frame": {"sequence": sequence, "scan_monotonic_ns": stamp},
                         "chassis": {"count": 97 * sequence, "target_encoder_rate": 1500,
                                     "measured_encoder_rate": 1490}, "previous_steer": -1,
                         "pose": [0, 0, sequence * 10 / 345], "registration_residual_mm": 9,
                         "observed_ns": stamp, "registration_started_ns": stamp,
                         "registration_finished_ns": stamp + 1})
        window, = evaluate(rows)["corner_response"]
        self.assertEqual(window, {"expected_turn_deg": 16.61, "lidar_turn_deg": 8.3, "turn_ratio": .5,
                                  "target_cnt_s": 1500, "direction": "left", "observed_cnt_s": 1490})
        rows[2]["pose"] = None
        self.assertEqual(evaluate(rows)["corner_response"], [])

    def test_comparison_requires_matching_field_conditions_and_finished_laps(self):
        baseline = {"run_id": "a", "source": "field", "recording_complete": True,
                    "map_sha256": "map", "chassis_sha256": "chassis", "direction": "ccw", "target_laps": 3,
                    "start_pose": [0, 0, 0],
                    "status": "lap_completed", "parked": True, "lap_times_ms": [3000, 4000, 4200]}
        candidate = dict(baseline, run_id="b", lap_times_ms=[3000, 3500, 3400])
        delta = "candidate_minus_baseline_ms"
        self.assertEqual(compare(baseline, candidate)[delta], -1300)
        for changes in ({"source": "preflight"}, {"map_sha256": "other map"},
                        {"recording_complete": False}, {"status": "blocked"}, {"parked": False},
                        {"start_pose": [100, 0, 0]}):
            with self.subTest(changes=changes):
                self.assertIsNone(compare(baseline, dict(candidate, **changes))[delta])


    def test_encoder_calibration_uses_independent_straight_wall_samples(self):
        calibration = EncoderCalibration()
        for straight in range(3):
            for step in range(15):
                distance = 1400 - 20 * step
                frame = {"sequence": straight * 20 + step,
                         "course": {"segments": [[distance, -220, distance, 220]]}}
                calibration.observe(frame, {"target_encoder_rate": 1000, "count": 97 * step}, 0)
            calibration.observe({}, {"target_encoder_rate": 1000}, -.65)
        result = calibration.report()
        self.assertTrue(result["verified"])
        self.assertEqual(result["counts_per_mm"], 4.85)
        self.assertEqual([row["wall_travel_mm"] for row in result["samples"]], [280] * 3)

    def test_profile_promotion_preserves_current_selection_without_a_matching_field_result(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            baseline, rolling = root / "fixed", root / "rolling"
            baseline.mkdir()
            rolling.mkdir()
            old = b"verified previous profile"
            candidate = b'{"chassis_sha256":"chassis","bands":[{"target_cnt_s":530},{"target_cnt_s":1000}]}'
            active = root / "speed-calibration.json"
            active.write_bytes(old)
            (rolling / active.name).write_bytes(candidate)
            complete = {"source": "field", "recording_complete": True, "status": "lap_completed", "parked": True,
                        "map_sha256": "same", "chassis_sha256": "chassis", "direction": "ccw", "target_laps": 3,
                        "start_pose": [0, 0, 0], "lap_times_ms": [4000] * 3, "mode": "rolling",
                        "speed_calibration_sha256": sha256(old).hexdigest()}
            (baseline / "summary.json").write_text(json.dumps(complete))
            result = dict(complete, mode="rolling", lap_times_ms=[3600] * 3,
                          speed_calibration_sha256=sha256(candidate).hexdigest())
            (rolling / "trace.jsonl").write_text("\n".join(json.dumps({"event": "command", "accepted": True,
                                                                    "target_cnt_s": gear}) for gear in (530, 1000)))
            (rolling / "summary.json").write_text(json.dumps(dict(result, start_pose=[43, 0, 0])))
            self.assertFalse(promote_profile(baseline, rolling, active)["promoted"])
            self.assertEqual(active.read_bytes(), old)
            (rolling / "summary.json").write_text(json.dumps(result))
            self.assertTrue(promote_profile(baseline, rolling, active)["promoted"])
            self.assertEqual(active.read_bytes(), candidate)
            self.assertEqual((root / (active.name + ".previous")).read_bytes(), old)

    def test_same_line_continuous_promotion_needs_measured_speed_for_every_band(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            fixed, rolling = root / "fixed", root / "rolling"
            line = b"recorded lap line"
            for run in (fixed, rolling):
                run.mkdir()
                (run / "line.npz").write_bytes(line)
            line_hash = sha256(line).hexdigest()
            profile = b'{"chassis_sha256":"chassis","bands":[{"target_cnt_s":530},{"target_cnt_s":1500},{"target_cnt_s":2000}]}'
            active = root / "open-line.json"
            (rolling / "speed-calibration.json").write_bytes(profile)
            common = {"source": "field", "recording_complete": True, "map_sha256": "same", "line_sha256": line_hash,
                      "chassis_sha256": "chassis", "direction": "ccw", "target_laps": 3, "start_pose": [0, 0, 0],
                      "status": "lap_completed", "parked": True}
            reference = dict(common, mode="fixed", lap_times_ms=[6100] * 3)
            candidate = dict(common, mode="rolling", lap_times_ms=[3500] * 3, speed_calibration_sha256=sha256(profile).hexdigest())
            (fixed / "summary.json").write_text(json.dumps(reference))
            (rolling / "summary.json").write_text(json.dumps(candidate))

            def record(high_speed):
                rows = []
                for target, measured in ((510, 504), (1420, 1446), (1940, high_speed)):
                    rows.append({"event": "command", "target_cnt_s": target, "accepted": True})
                    rows.append({"event": "scan", "pose": [0, 0, 0],
                                 "chassis": {"measured_encoder_rate": measured, "target_encoder_rate": target}})
                (rolling / "trace.jsonl").write_text("\n".join(map(json.dumps, rows)))

            record(1520)
            decision = promote_profile(fixed, rolling, active)
            self.assertFalse(decision["promoted"])
            self.assertEqual(decision["unverified_speed_bands"], [2000])
            self.assertFalse(active.exists())
            record(1870)
            (fixed / "summary.json").write_text(json.dumps(dict(reference, line_sha256="changed")))
            self.assertFalse(promote_profile(fixed, rolling, active)["promoted"])
            (fixed / "summary.json").write_text(json.dumps(reference))
            self.assertTrue(promote_profile(fixed, rolling, active)["promoted"])
            self.assertEqual(active.read_bytes(), profile)

            previous = dict(reference, mode="rolling", speed_calibration_sha256=sha256(profile).hexdigest())
            (fixed / "summary.json").write_text(json.dumps(previous))
            faster = json.loads(profile)
            faster["bands"].append({"target_cnt_s": 3300})
            content = json.dumps(faster).encode()
            (rolling / "speed-calibration.json").write_bytes(content)
            (rolling / "summary.json").write_text(json.dumps(dict(candidate, speed_calibration_sha256=sha256(content).hexdigest())))
            rows = [{"event": "command", "target_cnt_s": 3300, "accepted": True},
                    {"event": "scan", "pose": [0, 0, 0],
                     "chassis": {"measured_encoder_rate": 2500, "target_encoder_rate": 3300}}]
            (rolling / "trace.jsonl").write_text("\n".join(map(json.dumps, rows)))
            self.assertEqual(promote_profile(fixed, rolling, active)["unverified_speed_bands"], [3300])
            self.assertEqual(active.read_bytes(), profile)
            rows[-1]["chassis"]["measured_encoder_rate"] = 3050
            (rolling / "trace.jsonl").write_text("\n".join(map(json.dumps, rows)))
            self.assertTrue(promote_profile(fixed, rolling, active)["promoted"])
            self.assertEqual(active.read_bytes(), content)
            self.assertEqual(active.with_name(active.name + ".previous").read_bytes(), profile)


if __name__ == "__main__":
    unittest.main()
