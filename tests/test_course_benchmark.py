from hashlib import sha256
from importlib.util import find_spec
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cvpilot"))
HAS_NUMPY = find_spec("numpy") is not None
if HAS_NUMPY:
    import numpy as np

    from course_benchmark import CourseBenchmark, compare, evaluate, read_events, record_plan, tune_planner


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
                     target_cnt_s=530, accepted=True,
                     feedback={"drive_applied_output": "steer", "drive_applied_monotonic_ns": 1_036_000_000})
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

    def test_comparison_requires_matching_field_conditions_and_finished_laps(self):
        baseline = {"run_id": "a", "source": "field", "recording_complete": True,
                    "course_sha256": "course", "map_evidence_sha256": "map", "chassis_sha256": "chassis",
                    "start_pose": [0, 0, 0],
                    "status": "lap_completed", "parked": True, "first_command_to_finish_confirmation_ms": 11200}
        candidate = dict(baseline, run_id="b", first_command_to_finish_confirmation_ms=9900)
        delta = "candidate_minus_baseline_finish_confirmation_ms"
        self.assertEqual(compare(baseline, candidate)[delta], -1300)
        for changes in ({"source": "preflight"}, {"map_evidence_sha256": "other map"},
                        {"recording_complete": False}, {"status": "blocked"}, {"parked": False},
                        {"start_pose": [100, 0, 0]}):
            with self.subTest(changes=changes):
                self.assertIsNone(compare(baseline, dict(candidate, **changes))[delta])

    @unittest.skipUnless(find_spec("cv2") is not None, "LiDAR navigation requires OpenCV")
    def test_legacy_map_keeps_the_same_course_for_both_registered_starts(self):
        from course_map import CELL_MM, Pose, TURN_RADII
        from lidar_nav import CourseEvidence, Waypoint, run as navigate

        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "legacy-course.npz"
            trace = [(0, 0, 0), (1200, 0, 0), (1200, 1200, math.pi / 2), (0, 1200, math.pi), (140, 0, 0)]
            evidence = -np.ones((100, 100), np.int8)
            evidence[-1] = 1
            np.savez_compressed(source, evidence=evidence, origin=(-400, -400),
                                resolution_mm=CELL_MM, direction=1, initial=trace[0], pose=trace[-1],
                                axis=0, trace=trace, turns=4, status="lap_completed")
            config = root / "chassis.ini"
            config.write_text("fixture", encoding="utf-8")
            speed_config = root / "speed-calibration.json"
            speed_config.write_text(json.dumps({"chassis_sha256": sha256(config.read_bytes()).hexdigest(),
                                                "bands": [{"target_cnt_s": 800, "peak_cnt_s": 1100,
                                                           "coast_mm": 40, "min_turn_radius_mm": 550}]}), encoding="utf-8")
            state = {"status": "ok", "count": 400, "motor_enable": 0, "motor_pwm": 0,
                     "measured_encoder_rate": 0, "target_encoder_rate": 0}
            gateway = SimpleNamespace(DEFAULT_CONFIG=config, daemon_request=lambda _: state, reply_json=json.dumps)
            points = np.empty((0, 2))
            scan = {"course": {"right": None, "segments": []}}
            window = SimpleNamespace(target=Waypoint(850, 0, 0), corner=False, path=[None], limited_by="")
            reports = []
            for mode, fitted in (("segmented", Pose(134, 3, .01)), ("rolling", Pose(143, -2, -.01))):
                benchmark = CourseBenchmark(root / "runs", source, mode, execute=False)
                args = SimpleNamespace(map=benchmark.map, direction="ccw", new_lap=True, execute=False,
                                       speed_calibration=None, seconds=20)
                runner = SimpleNamespace(radii=TURN_RADII, scan=scan, max_rate=2000)

                def settle(**_):
                    runner.pose = fitted
                    return points, state

                runner.settle = settle
                try:
                    with (patch.dict(sys.modules, a733_chassis_ws=gateway), patch("lidar_nav.FieldRun", return_value=runner),
                          patch("lidar_nav.acquire", return_value=(scan, [points])), patch.object(CourseEvidence, "observe"),
                          patch("lidar_nav.DEFAULT_CALIBRATION", speed_config),
                          patch("lidar_nav.plan_course_window", return_value=window), patch("lidar_nav.record")):
                        self.assertEqual(navigate(args, benchmark), 0)
                finally:
                    reports.append(benchmark.finish("verified_departure"))
                copy = benchmark.directory / "speed-calibration.json"
                if mode == "rolling":
                    self.assertEqual(copy.read_bytes(), speed_config.read_bytes())
                else:
                    self.assertFalse(copy.exists())
            first, second = reports
            self.assertEqual(first["course_sha256"], second["course_sha256"])
            self.assertEqual(first["finish_line"], [140, 0, 0])
            self.assertEqual(first["finish_line"], second["finish_line"])
            self.assertNotEqual(first["start_pose"], second["start_pose"])
            self.assertEqual(first["speed_targets_cnt_s"], [530])
            self.assertEqual(second["speed_targets_cnt_s"], [800])
            self.assertEqual(second["speed_calibration_sha256"], sha256(speed_config.read_bytes()).hexdigest())

    @unittest.skipUnless(find_spec("cv2") is not None, "LiDAR planner replay requires OpenCV")
    def test_planner_replay_ranks_widths_using_the_saved_grid_and_points(self):
        from course_map import Map, Pose, TURN_RADII
        from course_route import CourseGate

        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            run = CourseBenchmark(root, root / "course.npz", "segmented", execute=False)
            free = np.ones((120, 120), bool)
            wall = np.zeros_like(free)
            wall[:, 68] = True
            gates = (CourseGate(Pose(230, 0, 0)), CourseGate(Pose(520, 0, 0)),
                     CourseGate(Pose(800, 0, 0), finish=True))
            start = Pose(-95, 0, 0)
            for occupied in (np.zeros_like(free), wall):
                record_plan(run.emit, source="parked", grid=Map(free & ~occupied, occupied, (-1200, -1200)),
                            start=start, gates=gates, index=0, radii=TURN_RADII, points=np.empty((0, 2)),
                            deadline=5.0, gate_count=1, submitted_ns=1_000_000_000)
            self.assertTrue(run.finish("preflight")["recording_complete"])
            self.assertEqual(len(list(run.directory.glob("grid-*.npz"))), 2)
            outcome = tune_planner([run.directory])
            self.assertEqual((outcome["source"], outcome["cases"]), ("planning_replay", 2))
            self.assertEqual(outcome["baseline"]["verified_cases"], 1)
            self.assertEqual(outcome["candidates"][0]["verified_gates"], 3)
            self.assertEqual(outcome["candidate_gate_count"], 3)


if __name__ == "__main__":
    unittest.main()
