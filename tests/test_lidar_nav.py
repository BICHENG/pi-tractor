import importlib.util
from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
from queue import Queue
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


HAS_VISION_LIBRARIES = all(importlib.util.find_spec(name) for name in ("cv2", "numpy"))
if HAS_VISION_LIBRARIES:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cvpilot"))
    import numpy as np

    from course_map import AXLE_TO_LIDAR, CELL_MM, TURN_RADII, LapLine, Map, Pose, Primitive, Registration, move, plan, scan_points
    from course_obstacles import RoundObstacles
    from course_speed import SpeedBand, SpeedCalibration
    from course_trial import TrialBlocked
    from course_benchmark import CourseBenchmark
    from lidar_nav import CourseEvidence, Laps, NoForwardArc, drive_laps, line_command, local_drive, recover_lane, start_on_straight, wall_steer
    from mapped_course import COUNTS_PER_MM, FORWARD_COAST_MM, FieldRun, check_reverse_sweep


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float
    radius: float = 85

    def allows(self, pose):
        return True

    def reached(self, pose):
        return self.distance(pose) <= self.radius

    def distance(self, pose):
        return math.hypot(self.x - pose.x, self.y - pose.y)


@unittest.skipUnless(HAS_VISION_LIBRARIES, "LiDAR navigation requires OpenCV and NumPy")
class LidarNavigationTest(unittest.TestCase):
    def setUp(self):
        self.grid = Map(np.ones((120, 120), bool), np.zeros((120, 120), bool), (-1200, -1200))
        self.pose = Pose(-95, 0, 0)

    def test_three_continuous_laps_stop_once_at_start(self):
        self.check_laps("fixed", ())

    def test_fixed_reference_laps_follow_the_fitted_line_and_preserve_its_input_map(self):
        self.check_laps("fixed", (), fitted=True)

    def test_joining_the_fitted_line_counts_only_complete_laps(self):
        self.check_laps("fixed", (), fitted=True, start_angle=math.pi)

    def test_parked_pose_tolerates_intermittent_wall_alignment_outliers(self):
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.count, runner.on_pose = self.pose, 42, None
        state = {"status": "ok", "count": 42, "motor_enable": 0, "motor_pwm": 0,
                 "measured_encoder_rate": 0, "target_encoder_rate": 0}
        positions = iter([0, 0, 0, 0, 25] * 5)

        def scan(*_args, **_kwargs):
            position = next(positions, None)
            if position is None:
                return None
            runner.pose = Pose(self.pose.x, position, self.pose.yaw)
            return (), state, 0.

        runner.next_scan = scan
        _, stopped = runner.settle(initial=True)
        self.assertEqual(runner.pose, self.pose)
        self.assertEqual(stopped["count"], 42)

    def test_registration_rejects_a_pose_that_loses_support_after_motion_projection(self):
        origin = (-800, -800)
        occupied = np.zeros((160, 200), dtype=bool)
        x = np.arange(300, 2300, CELL_MM)
        side = np.column_stack((x, np.full_like(x, 480)))
        end = np.column_stack((np.full(9, 1500), np.arange(-80, 100, CELL_MM)))
        ix, iy = ((np.vstack((side, end)) - origin) // CELL_MM).T
        occupied[iy, ix] = True
        registration = Registration(Map(~occupied, occupied, origin))
        points = np.repeat(np.vstack((side, np.repeat(end, 40, axis=0))), 2, axis=0)
        self.assertIsNone(registration.locate(points, Pose(-21, 0, 0), constrain_motion=True))

    def test_lap_crossing_can_be_away_from_parking(self):
        laps = Laps(Pose(0, 300, 0), 1, 3, gate=Pose(0, 0, 0))
        laps.previous = Pose(-20, 0, 0)
        laps.turned = math.tau
        on_race_line = Pose(20, 0, 0)
        self.assertEqual(laps.observe(on_race_line), .5)
        self.assertFalse(laps.at_home(on_race_line))

    def test_start_line_leaves_room_to_stop_before_the_corner(self):
        wall = {"mm": 281, "heading_deg": 2.2}
        straight = {"course": {"right": wall, "segments": [[1900, -250, 1900, 280]]}}
        corner = {"course": {"right": wall, "segments": [[580, -250, 690, 280]]}}
        angled = {"course": {"right": {**wall, "heading_deg": 25}, "segments": []}}
        self.assertTrue(start_on_straight(straight, 1, TURN_RADII))
        self.assertFalse(start_on_straight(corner, 1, TURN_RADII))
        self.assertFalse(start_on_straight(angled, 1, TURN_RADII))

    def test_rolling_rejoin_finishes_but_repeated_blockage_stops(self):
        self.check_laps("rolling", (60,))
        self.check_laps("rolling", (60, 65))

    def test_obstacle_positions_reset_and_a_live_red_marker_selects_the_right_side(self):
        line = SimpleNamespace(xy=np.column_stack((np.arange(0, 1500, 20), np.zeros(75))),
                               stations=np.arange(0, 1500, 20), length=3400, yaw=np.zeros(75))
        registration = SimpleNamespace(grid=self.grid, distance_to_wall=np.full(self.grid.free.shape, 450))
        scan = {"sequence": 20, "course": {"forward_deg": 90},
                "points": [(9000 + a, 710) for a in range(-300, 301, 75)]}
        obstacles = RoundObstacles(line, registration)
        obstacles.camera = Mock()
        obstacles.camera.read.return_value = SimpleNamespace(image=None, valid_until=time.monotonic() + 2)
        obstacles.colors = {}
        pose = Pose(0, 0, 0)
        with patch("course_obstacles.pillar_color", return_value="RED"):
            self.assertEqual(len(obstacles.observe(scan, pose)), 1)
            self.assertEqual(len(obstacles.observe({**scan, "sequence": 21}, pose)), 0)
        self.assertEqual(len(obstacles.summary()), 1)
        steer, distance, passage = obstacles.ahead(pose, 0, 21, TURN_RADII, 0)
        self.assertGreater(steer, 0)
        self.assertGreater(distance, 650)
        self.assertEqual(passage.side, -1)
        _, distance, stale_passage = obstacles.ahead(pose, 0, 65, TURN_RADII, 0)
        self.assertGreater(distance, 650)
        self.assertIsNone(stale_passage)
        self.assertEqual(RoundObstacles(line, registration).summary(), [])

    def test_wall_maintenance_uses_repeated_views_and_ignores_interior_objects(self):
        origin = (-200, -200)
        values = np.full((60, 100), -5, dtype=np.int8)
        values[(400 - origin[1]) // CELL_MM, :] = 6
        evidence = CourseEvidence(values, origin)
        registration = Registration(evidence.grid())
        rows = []
        for x in (0, 160, 320, 480):
            pose = Pose(x, 0, 0)
            world = [(p, 420) for p in range(570, 1580, 15)] + [(1040, 160)]
            scan = []
            for px, py in world:
                dx = px - pose.lidar()[0]
                scan.append((round(9000 + math.degrees(math.atan2(-py, dx))*100), round(math.hypot(dx, py))))
            rows.append({"event": "scan", "pose": [pose.x, pose.y, pose.yaw], "registration_residual_mm": 7,
                         "chassis": {"measured_encoder_rate": 0}, "previous_steer": 0,
                         "frame": {"points": scan, "course": {"forward_deg": 90}}})
        self.assertIs(evidence.maintained(registration, rows[:2]), evidence)
        result = evidence.maintained(registration, rows)
        self.assertGreater(result.values[31, 62], 0)
        self.assertLess(result.values[18, 62], 0)
        self.assertEqual(evidence.values[31, 62], -5)

    def check_laps(self, mode, blocked_scans, *, fitted=False, start_angle=0):
        home = Pose(0, 0, 0)
        idle = {"count": 0, "status": "ok", "target_encoder_rate": 0, "measured_encoder_rate": 0,
                "motor_pwm": 0, "motor_enable": 0}
        moving = {**idle, "target_encoder_rate": 530, "measured_encoder_rate": 530}
        points = np.empty((0, 2))
        radius = 450 if fitted else 700
        launch = Pose(radius * math.sin(start_angle), radius * (1 - math.cos(start_angle)), start_angle)
        crossings = 4 if start_angle else 3
        turns = iter(np.arange(start_angle + .05, crossings * math.tau + .091, .05))
        scan = {"course": {"right": {"mm": 320, "heading_deg": 0}, "front_mm": 2000, "segments": []}}
        runner = Mock(pose=home, scan=scan, radii=TURN_RADII, previous_steer=0,
                      registration_valid=True, registration_error_mm=8)
        runner.control.command_sent_ns = 1
        runner.state.return_value = idle

        def settle(**kwargs):
            runner.pose = launch if kwargs.get("initial") else home
            return points, idle

        def step(_deadline, **_scan_options):
            if runner.next_scan.call_count == 2:
                self.assertIs(runner.registration, initial_registration if fitted else updated_registration)
            angle = next(turns)
            runner.pose = Pose(radius * math.sin(angle), radius * (1 - math.cos(angle)), angle)
            runner.scan = {**scan, "scan_monotonic_ns": round(angle * 1e9)}
            return points, moving, time.monotonic() + .1

        runner.settle.side_effect = settle
        runner.next_scan.side_effect = step

        def choose(*args, **kwargs):
            if runner.next_scan.call_count in blocked_scans:
                raise NoForwardArc("No forward arc")
            return local_drive(*args, **kwargs)

        slam = Mock()
        slam.grid = self.grid
        initial_registration, updated_registration = Mock(), Mock()
        slam.registration = initial_registration

        def fuse(_pose, _points):
            if slam.registration is updated_registration:
                return False
            slam.registration = updated_registration
            return True

        slam.fuse.side_effect = fuse
        start_match = Mock()
        start_match.locate.side_effect = lambda cloud, pose: (pose, 2)
        with TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / "chassis.ini"
            config.write_text("synthetic chassis")
            gateway = SimpleNamespace(DEFAULT_CONFIG=config, daemon_request=lambda request: json.dumps(idle),
                                      reply_json=lambda reply: reply)
            args = SimpleNamespace(map=root / "course.npz", execute=True, benchmark=mode, direction="ccw",
                                   laps=3, seconds=10, speed_calibration=None, speed=530, line=None, reference=None,
                                   obstacles=False, colored_obstacles=False)
            if fitted:
                args.reference = root
                args.map.write_bytes(b"original input map")
                args.line = root / "line.npz"
                angle = np.linspace(0, math.tau, 400, endpoint=False)
                radius_m = radius / 1000
                np.savez(args.line, s_m=angle * radius_m, x_m=radius_m * np.sin(angle), y_m=radius_m * (1-np.cos(angle)),
                         yaw_rad=angle, curvature_m_inv=np.full_like(angle, 1 / radius_m), lap_length_m=math.tau * radius_m)
            with patch("course_benchmark.Queue", return_value=Queue()):
                benchmark = CourseBenchmark(root / "runs", args.map, mode, execute=True)
            with (patch.dict(sys.modules, a733_chassis_ws=gateway), patch("lidar_nav.acquire", return_value=[scan] * 10),
                  patch("lidar_nav.load_slam", return_value=(slam, launch)), patch("lidar_nav.FieldRun", return_value=runner),
                  patch("lidar_nav.CourseEvidence"), patch("lidar_nav.scan_points", return_value=points),
                  patch("lidar_nav.Preview"), patch("lidar_nav.Registration", return_value=start_match),
                  patch("lidar_nav.DEFAULT_CALIBRATION", root / "unused-profile.json"),
                  patch("lidar_nav.local_drive", side_effect=choose),
                  patch("lidar_nav.recover_lane", side_effect=lambda *args, **kwargs: (0, points, idle, time.monotonic()+.1))
                  as recovery):
                self.assertEqual(drive_laps(args, benchmark), int(len(blocked_scans) > 1))
            self.assertEqual(recovery.call_count, bool(blocked_scans))
            runner.halt.assert_called_once_with(hold_steering=True)
            runner.release.assert_called_once_with()
            self.assertEqual(benchmark.summary["stops"]["planned"], int(bool(blocked_scans)))
            if len(blocked_scans) > 1:
                self.assertEqual(benchmark.summary["status"], "blocked")
                slam.evidence.save.assert_called_once()
                self.assertEqual(slam.evidence.save.call_args.args[0], benchmark.map)
            else:
                self.assertGreater(runner.drive.call_count, 425 if start_angle else 300)
                self.assertEqual(benchmark.summary["laps"], 3)
                self.assertEqual(len(benchmark.summary["lap_times_ms"]), 3)
                if fitted:
                    self.assertEqual({command.args[1] for command in runner.drive.call_args_list}, {530})
                    self.assertTrue(all(-1 <= command.args[0] < 0 for command in runner.drive.call_args_list))
                    self.assertEqual(args.map.read_bytes(), b"original input map")
                    slam.fuse.assert_not_called()
                    slam.evidence.save.assert_called_once()

    def test_arc_steers_around_a_close_obstacle_or_stops(self):
        runner = Mock(radii=TURN_RADII)
        points = np.empty((0, 2))
        runner.feasible.side_effect = lambda points, travel, steer, margin: steer == -.32
        state = {"measured_encoder_rate": 530, "target_encoder_rate": 530}
        steer, rate, _ = local_drive(runner, points, 0, state, time.monotonic() + .15, None)
        self.assertEqual((steer, rate), (-.32, 530))
        runner.feasible.side_effect = None
        runner.feasible.return_value = False
        with self.assertRaises(TrialBlocked):
            local_drive(runner, points, 0, state, time.monotonic() + .15, None)

    def test_fitted_line_tracks_through_the_start_and_sets_speed_from_curvature(self):
        angle = np.linspace(0, math.tau, 720, endpoint=False)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "line.npz"
            np.savez(path, s_m=angle, x_m=np.cos(angle), y_m=np.sin(angle),
                     yaw_rad=angle + math.pi / 2, curvature_m_inv=np.ones_like(angle), lap_length_m=math.tau)
            line = LapLine(path)
        calibration = SpeedCalibration((SpeedBand(1000, 1500, 55, 1 / 345),
                                        SpeedBand(2000, 2350, 125, 1 / 850),
                                        SpeedBand(2500, 3050, 125, 1 / 1200)))
        runner = Mock(pose=Pose(*line.xy[-1], line.yaw[-1]), radii=TURN_RADII)
        pace = calibration.plan_line(line.stations, line.bends, line.length)
        steer, cross_track, heading, target, _ = line_command(line, runner, calibration, pace)
        self.assertAlmostEqual(steer, -.345)
        self.assertAlmostEqual(line.peak_steering(TURN_RADII), .345)
        self.assertEqual((cross_track, heading, target), (0, 0, 2282))
        self.assertEqual(line_command(line, runner, calibration, pace, finishing=True)[-2], 1116)

    def test_slanted_wall_still_calls_for_a_turn(self):
        scan = {"course": {"right": None, "segments": [[150, -400, 550, 400]]}}
        self.assertEqual(wall_steer(scan, 1, TURN_RADII), -1)

    def test_fixed_1000_requires_longer_braking_clearance(self):
        runner = Mock(radii=TURN_RADII)
        runner.feasible.side_effect = lambda points, travel, steer, margin: travel <= 90
        state = {"measured_encoder_rate": 0, "target_encoder_rate": 0}
        points = np.empty((0, 2))
        self.assertEqual(local_drive(runner, points, 0, state, time.monotonic() + .15, None)[1], 530)
        with self.assertRaisesRegex(TrialBlocked, "braking clearance"):
            local_drive(runner, points, 0, state, time.monotonic() + .15, None, forward_rate=1000)

    def test_rolling_band_checks_its_full_preview_beyond_the_default_horizon(self):
        rolling = SpeedCalibration((SpeedBand(530, 850, 40, 1/240), SpeedBand(1000, 1450, 55, 1/345)))
        runner = Mock(radii=TURN_RADII, registration_error_mm=5, registration_full_support=True)
        state = {"measured_encoder_rate": 530, "target_encoder_rate": 530}
        points = np.empty((0, 2))
        _, rate, preview = local_drive(runner, points, 0, state, time.monotonic() + .15, rolling)
        self.assertEqual(rate, 1000)
        self.assertGreater(preview, 180)
        runner.feasible.side_effect = lambda points, travel, steer, margin: travel <= 180
        self.assertEqual(local_drive(runner, points, 0, state, time.monotonic() + .15, rolling)[1], 530)

    def test_valid_partial_pose_can_use_medium_speed(self):
        runner = Mock(radii=TURN_RADII, registration_valid=True, registration_full_support=False,
                      registration_error_mm=12, previous_steer=0)
        runner.feasible.return_value = True
        points = np.empty((0, 2))
        state = {"measured_encoder_rate": 0, "target_encoder_rate": 0}
        calibration = SpeedCalibration((SpeedBand(1000, 1400, 55, 1/345),
                                        SpeedBand(1500, 1800, 70, 1/345),
                                        SpeedBand(2000, 2350, 125, 1/850)))

        def rate():
            return local_drive(runner, points, 0, state, time.monotonic() + .2, calibration,
                               lateral_error_mm=0, heading_error=0)[1]

        self.assertEqual(rate(), 1500)
        runner.registration_valid = False
        runner.registration_error_mm = math.inf
        self.assertEqual(rate(), 1000)
        runner.registration_valid = runner.registration_full_support = True
        runner.registration_error_mm = 12
        self.assertEqual(rate(), 2000)

    def test_fitted_line_can_use_a_high_band_with_a_verified_forward_sweep(self):
        calibration = SpeedCalibration((SpeedBand(1000, 1400, 55, 1 / 345),
                                        SpeedBand(1500, 2100, 70, 1 / 345),
                                        SpeedBand(2500, 3050, 125, 1 / 400)), mapped_line=True)
        runner = Mock(radii=TURN_RADII, registration_valid=True, registration_full_support=False,
                      registration_error_mm=18, previous_steer=0)
        runner.feasible.return_value = True
        state = {"measured_encoder_rate": 0, "target_encoder_rate": 0}
        points = np.empty((0, 2))

        def target(ceiling=math.inf):
            return local_drive(runner, points, -.65, state, time.monotonic() + .15, calibration,
                               lateral_error_mm=38, heading_error=math.radians(8), speed_ceiling=ceiling)[1]

        self.assertEqual(target(), 2500)
        self.assertEqual(target(1750), 1750)
        self.assertEqual(calibration.current_limits(1700, 1750), (calibration.bands[-1].stopping, 1 / 345))
        runner.feasible.side_effect = lambda points, travel, steer, margin: travel <= 195
        self.assertEqual(target(), 1000)

    def test_speed_limit_prepares_before_the_same_section_on_each_lap(self):
        calibration = SpeedCalibration((SpeedBand(1000, 1400, 55, 1 / 345),
                                        SpeedBand(2500, 3050, 125, 1 / 400)),
                                       mapped_line=True, line_limits=((5140, 5360, 1500),),
                                       line_sha256="fitted")
        calibration.check_line("fitted", 6140)
        with self.assertRaisesRegex(ValueError, "different fitted line"):
            calibration.check_line("previous", 6140)
        self.assertEqual(calibration.line_rate(5220, 6140), 1500)
        self.assertEqual(calibration.line_rate(5100, 6140), calibration.line_rate(5400, 6140))
        self.assertGreater(calibration.line_rate(5100, 6140), 1500)
        self.assertEqual(calibration.line_rate(4500, 6140), 2500)
    def test_high_speed_keeps_curvature_limited_correction_while_slowing(self):
        calibration = SpeedCalibration((SpeedBand(530, 950, 35, 1/345),
                                        SpeedBand(1000, 1450, 55, 1/345),
                                        SpeedBand(2000, 2350, 125, 1/2500)))
        runner = Mock(radii=TURN_RADII, previous_steer=0, registration_error_mm=5,
                      registration_full_support=True)
        runner.feasible.return_value = True
        points = np.empty((0, 2))
        state = {"measured_encoder_rate": 1950, "target_encoder_rate": 2000}
        for desired, expected in ((-.32, -345/2500), (.32, 240/2500)):
            with self.subTest(desired=desired):
                steer, rate, preview = local_drive(runner, points, desired, state, time.monotonic() + .15,
                                                   calibration, lateral_error_mm=5, heading_error=math.radians(2))
                self.assertAlmostEqual(steer, expected)
                self.assertEqual(rate, 1000)
                self.assertGreaterEqual(preview, calibration.bands[-1].stopping)

    def test_straight_fallback_cannot_unlock_high_speed_during_a_turn(self):
        calibration = SpeedCalibration((SpeedBand(530, 950, 35, 1/345),
                                        SpeedBand(1000, 1450, 55, 1/345),
                                        SpeedBand(2000, 2350, 125, 1/2500)))
        runner = Mock(radii=TURN_RADII, previous_steer=0, registration_error_mm=5,
                      registration_full_support=True)
        runner.feasible.side_effect = lambda points, travel, steer, margin: steer == 0
        state = {"measured_encoder_rate": 900, "target_encoder_rate": 1000}
        points = np.empty((0, 2))
        steer, rate, _ = local_drive(runner, points, -.32, state, time.monotonic() + .15,
                                     calibration, lateral_error_mm=5, heading_error=math.radians(2))
        self.assertEqual((steer, rate), (0, 1000))

    def test_close_side_return_remains_in_plan_map(self):
        angle = np.linspace(0, math.tau, 144, endpoint=False)
        ring = 800 * np.column_stack((np.cos(angle), np.sin(angle)))
        side_hit = (-48, 134)
        scan = np.vstack((ring, side_hit))
        evidence = CourseEvidence()
        pose = Pose(-95, 0, 0)

        evidence.observe(pose, [scan, scan.copy()])

        x, y = np.rint((np.array(side_hit) - evidence.origin) / CELL_MM).astype(int)
        self.assertGreater(evidence.values[y, x], 0)
        self.assertFalse(evidence.grid().clear(pose))

    def test_front_sector_uses_the_calibrated_heading_and_keeps_near_obstacles(self):
        rays = [(35900, 42), (10, 400), (8900, 500), (8901, 600), (26900, 700), (26899, 800), (17900, 900)]
        points = scan_points({"points": rays, "course": {"forward_deg": 359}})
        np.testing.assert_allclose(np.linalg.norm(points, axis=1), [42, 400, 500, 700])
        np.testing.assert_allclose(points[[0, 2, 3]], [[42, 0], [0, -500], [0, 700]], atol=1e-10)

    def test_front_sector_uses_timing_from_the_complete_revolution(self):
        points = scan_points({"points": [(18090, 100), (9090, 500), (90, 200)],
                              "course": {"forward_deg": 90.9}, "hz": 10,
                              "sweep_direction": -1, "sweep_end_cd": 90}, rate=360)
        np.testing.assert_allclose(points, [[-18, -100], [491, 0], [0, 200]], atol=1e-10)

    def test_a_forward_scan_cannot_verify_a_reverse_path(self):
        points = scan_points({"points": [(0, 600), (18000, 900)], "course": {"forward_deg": 0}})
        with self.assertRaisesRegex(TrialBlocked, "requires live rear clearance"):
            check_reverse_sweep(self.grid, self.pose, Waypoint(-55, 0, 0),
                                Primitive(Pose(-55, 0, 0), -55, 0), points, 10)

    def test_course_recovery_checks_recent_rays_new_hits_and_time_to_stop(self):
        angles = np.linspace(-math.pi / 2, math.pi / 2, 181)
        c, s = np.cos(angles), np.sin(angles)

        def cloud(x):
            distance = np.minimum((370 - x - 95) / np.maximum(c, 1e-9), 400 / np.maximum(np.abs(s), 1e-9))
            return np.column_stack((c * distance, s * distance))

        def state(x, moving=False):
            return {"status": "ok", "count": round(x * COUNTS_PER_MM), "target_encoder_rate": -650 if moving else 0,
                    "measured_encoder_rate": -650 if moving else 0, "motor_pwm": -30 if moving else 0,
                    "motor_enable": int(moving)}

        cases = ((None, 5), ("verify a recovery route", 0), ("remaining reverse sweep", 1), ("within one second", 5))
        for failure, expected_commands in cases:
            with self.subTest(failure=failure):
                now = 10.0
                runner = Mock(radii=TURN_RADII, registration_error_mm=8)
                scans = iter((-16, -32, -48, -64, -80))

                def read(x, moving):
                    runner.pose = Pose(x, 0, 0)
                    runner.scan = {"scan_monotonic_ns": round(now * 1e9),
                                   "course": {"right": None, "segments": []}}
                    points = cloud(x)
                    if moving and failure == "remaining reverse sweep":
                        points = np.vstack((points, (10, 135)))
                    return points, state(x, moving)

                def settle(**_options):
                    nonlocal now
                    if runner.settle.call_count == 1:
                        return read(0, False)
                    now += .4
                    return read(-96, False)

                def next_scan(_deadline, **_options):
                    nonlocal now
                    now = round(now + .1, 3)
                    points, chassis = read(next(scans), True)
                    return points, chassis, now + .18

                def stopped():
                    nonlocal now
                    now += .51 if failure == "within one second" else .15
                    return state(-96)

                runner.settle.side_effect = settle
                runner.next_scan.side_effect = next_scan
                runner.state.side_effect = stopped
                oldest = 6_000_000_000 if failure == "verify a recovery route" else 9_000_000_000
                history = [(oldest, Pose(x, 0, 0), cloud(x))
                           for x in (-350, -250, -200)]
                emit = Mock()
                with patch("lidar_nav.time.monotonic", side_effect=lambda: now):
                    if failure is None:
                        steer, _, chassis, expiry = recover_lane(runner, history, 1, 180, 15, emit)
                        self.assertEqual((steer, chassis["count"]), (0, -466))
                        self.assertAlmostEqual(expiry, now + .18)
                        emit.assert_any_call("reverse_stopped", travel_mm=96.1, command_s=.5, stopped_s=.65)
                    else:
                        with self.assertRaisesRegex(TrialBlocked, failure):
                            recover_lane(runner, history, 1, 180, 15, emit)
                self.assertEqual(runner.drive.call_count, expected_commands)
                for command in runner.drive.call_args_list:
                    steer, rate, validity = command.args
                    self.assertEqual((steer, rate), (0, -650))
                    self.assertLessEqual(validity, 10.5)

    def test_scan_can_recover_after_one_rejected_registration(self):
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.radii, runner.grid = self.pose, TURN_RADII, self.grid
        runner.passage = Waypoint(100, 0, 0)
        runner.seq, runner.count, runner.previous_steer, runner.on_pose = 0, 0, 0, None
        state = {"measured_encoder_rate": 0, "count": 0, "aux_button_seq": 0, "aux_sensor_done_seq": 0}
        runner.initial, runner.state = state, Mock(return_value=state)
        runner.registration = Mock()
        runner.registration.locate.side_effect = [None, (self.pose, 9)]
        frame = {"points": [(0, 600)], "course": {"forward_deg": 0}, "hz": 10}
        finished = time.monotonic() + 1
        with patch("mapped_course.fetch_scan", side_effect=[(dict(frame, sequence=1), 0), (dict(frame, sequence=2), finished)]):
            points, _, valid = runner.next_scan(finished)
        np.testing.assert_equal(points, [[600, 0]])
        self.assertEqual((runner.seq, valid, runner.registration_error_mm), (2, finished, 9))

        runner.registration.locate.side_effect = None
        runner.registration.locate.return_value = None
        with patch("mapped_course.fetch_scan", return_value=(dict(frame, sequence=3), 0)), \
                patch("mapped_course.time.monotonic", side_effect=[0.0, 1.0]):
            with self.assertRaisesRegex(TrialBlocked, "could not register"):
                runner.next_scan(.5)

    def test_partial_front_view_requires_independent_wall_geometry(self):
        longitudinal = np.arange(0, 1160, CELL_MM)
        side = np.column_stack((longitudinal, np.full_like(longitudinal, 480)))
        opposite = side * (1, -1)
        lateral = np.arange(-460, 480, CELL_MM)
        end = np.column_stack((np.full_like(lateral, 1160), lateral))
        occupied = np.zeros_like(self.grid.occupied)
        cells_x, cells_y = ((np.vstack((side, opposite, end)) - self.grid.origin) // CELL_MM).T
        occupied[cells_y, cells_x] = True
        registration = Registration(Map(~occupied, occupied, self.grid.origin))
        guess = Pose(-89, -6, math.radians(.2))

        def obscured(known):
            outliers = np.column_stack((np.linspace(540, 740, len(known)), np.zeros(len(known))))
            return np.repeat(np.vstack((known, outliers)), 2, axis=0)

        wall_pair = np.vstack((side[6:46], end[8:26]))
        result = registration.locate(obscured(wall_pair), guess)
        self.assertIsNotNone(result)
        self.assertLess(math.dist((result[0].x, result[0].y), (self.pose.x, self.pose.y)), 10)
        self.assertFalse(registration.full_support)
        self.assertIsNone(registration.locate(obscured(np.vstack((side[6:36], opposite[6:36]))), guess))
        self.assertIsNone(registration.locate(obscured(np.repeat(wall_pair[::4], 4, axis=0)), guess))
        self.assertIsNotNone(registration.locate(np.repeat(wall_pair, 2, axis=0), guess))
        self.assertTrue(registration.full_support)

    def test_tracking_uses_visible_static_wall_and_keeps_the_encoder_along_it(self):
        wall_x = np.arange(80, 1020, CELL_MM)
        end_y = np.arange(-400, 700, CELL_MM)
        wall = np.column_stack((wall_x, np.full_like(wall_x, -320)))
        end = np.column_stack((np.full_like(end_y, 1080), end_y))
        occupied = np.zeros_like(self.grid.occupied)
        x, y = ((np.vstack((wall, end)) - self.grid.origin) // CELL_MM).T
        occupied[y, x] = True
        registration = Registration(Map(~occupied, occupied, self.grid.origin))
        returns = np.vstack((np.column_stack((np.arange(95, 880, 6), np.full(131, -320))),
                             np.column_stack((np.full(240, 700), np.linspace(-290, 700, 240)))))
        prior = Pose(-95, 12, 0)
        self.assertIsNone(registration.locate(returns, prior, constrain_motion=True))
        match, _ = registration.track_visible_walls(returns, prior)
        self.assertAlmostEqual(match.x, prior.x, delta=2)
        self.assertAlmostEqual(match.y, 0, delta=5)
        self.assertFalse(registration.full_support)

    def test_two_mapped_walls_restore_the_heading_before_selecting_points(self):
        along = np.arange(-100, 1090, CELL_MM)
        occupied = np.zeros_like(self.grid.occupied)
        walls = np.vstack((np.column_stack((along, np.full_like(along, -440))),
                           np.column_stack((along, np.full_like(along, 600)))))
        x, y = ((walls - self.grid.origin) // CELL_MM).T
        occupied[y, x] = True
        registration = Registration(Map(~occupied, occupied, self.grid.origin))
        yaw = math.radians(6)
        points = np.repeat(walls[walls[:, 0] >= 0], 2, axis=0)
        points = points @ ((math.cos(yaw), -math.sin(yaw)), (math.sin(yaw), math.cos(yaw)))
        guess = Pose(-AXLE_TO_LIDAR*math.cos(yaw), -AXLE_TO_LIDAR*math.sin(yaw), math.radians(-8))
        course = {"left": {"mm": 600, "heading_deg": -6}, "right": {"mm": 440, "heading_deg": -6}}
        corrected, _ = registration.track_visible_walls(points, guess, course=course)
        self.assertAlmostEqual(math.degrees(corrected.yaw), 6, delta=1.5)
        self.assertAlmostEqual(corrected.x, guess.x, delta=3)

    def test_recovered_scan_preserves_time_to_send_before_the_old_command_expires(self):
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.radii, runner.grid = self.pose, TURN_RADII, self.grid
        runner.passage = None
        runner.seq, runner.count, runner.previous_steer, runner.on_pose = 0, 0, 0, None
        runner.drive_until = 10.08
        state = {"measured_encoder_rate": 2000, "count": 0, "aux_button_seq": 0, "aux_sensor_done_seq": 0}
        runner.initial, runner.state = state, Mock(return_value=state)
        runner.registration = Mock()
        runner.registration.locate.return_value = None
        runner.registration.recover.return_value = self.pose, 9
        frame = {"sequence": 1, "points": [(0, 600)], "course": {"forward_deg": 0, "fov_deg": 180}, "hz": 10}
        with patch("mapped_course.fetch_scan", return_value=(frame, 10.18)), \
                patch("mapped_course.time.monotonic", return_value=10.01):
            _, _, valid = runner.next_scan(10.22)
        self.assertEqual(valid, 10.18)
        self.assertAlmostEqual(runner.registration.recover.call_args.args[-1], 10.045)

        runner.control = Mock()
        with patch("mapped_course.time.monotonic", return_value=10.081):
            with self.assertRaisesRegex(TrialBlocked, "too late to continue"):
                runner.drive(0, 2000, valid)
        runner.control.set_control.assert_not_called()

    def test_partial_view_tracks_the_known_wall_before_spending_time_on_other_returns(self):
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.radii, runner.grid, runner.passage = self.pose, TURN_RADII, self.grid, None
        runner.seq, runner.count, runner.previous_steer, runner.on_pose = 1, 0, 0, None
        runner.scan = {"sequence": 1}
        runner.registration_full_support = False
        runner.drive_until = 10.08
        state = {"measured_encoder_rate": 1000, "count": 0, "aux_button_seq": 0, "aux_sensor_done_seq": 0}
        runner.initial, runner.state = state, Mock(return_value=state)
        runner.registration = Mock(full_support=False)
        runner.registration.track_visible_walls.return_value = self.pose, 6
        frame = {"sequence": 2, "points": [(0, 600)], "course": {"forward_deg": 0, "fov_deg": 180}, "hz": 10}
        with patch("mapped_course.fetch_scan", return_value=(frame, 10.18)), \
                patch("mapped_course.time.monotonic", return_value=10.01):
            runner.next_scan(10.22)
        runner.registration.locate.assert_not_called()
        runner.registration.track_visible_walls.assert_called_once()
        self.assertEqual(runner.recovered_drive_by, 10.08)

    def test_two_equally_good_wall_matches_cannot_restart_drive(self):
        y = np.arange(-460, 500, CELL_MM)
        x = np.arange(340, 840, CELL_MM)
        first = np.vstack((np.column_stack((np.full_like(y, 820), y)),
                           np.column_stack((x, np.full_like(x, 480)))))
        second = first + 60
        scan = np.repeat(first - (AXLE_TO_LIDAR, 0), 2, axis=0)
        prior = Pose(30, 30, 0)
        for walls, expected in ((first, (0, 0)), (second, (60, 60)), (np.vstack((first, second)), None)):
            occupied = np.zeros_like(self.grid.occupied)
            occupied[10, 18:54] = True  # A distant wall outside this scan.
            gx, gy = ((walls - self.grid.origin) // CELL_MM).T
            occupied[gy, gx] = True
            registration = Registration(Map(~occupied, occupied, self.grid.origin))
            match = registration.recover(scan, prior, math.inf)
            if expected is None:
                self.assertIsNone(match)
            else:
                self.assertIsNotNone(match)
                pose, error = match
                np.testing.assert_allclose((pose.x, pose.y), expected, atol=1e-6)
                self.assertAlmostEqual(error, 0)

    def test_course_search_does_not_accept_a_path_after_its_deadline(self):
        now = 0

        def first_scan(_travel, _steer):
            nonlocal now
            now = 2
            return True

        with patch("course_map.time.monotonic", side_effect=lambda: now):
            path, expanded = plan(self.grid, self.pose, Waypoint(500, 0, 0), first_step=first_scan, deadline=1)
        self.assertEqual(path, [])
        self.assertEqual(expanded, 1)

    def test_forward_stop_centers_steering_after_the_encoder_stops(self):
        runner = FieldRun.__new__(FieldRun)
        runner.claimed, runner.control = True, Mock()
        runner.on_state = Mock()
        runner.previous_steer = .4
        runner.steering_limits = dict(gamma=1, left_raw=1, right_raw=1, reverse=False)
        runner.ws_frame = lambda message: message
        runner.ws_recv = Mock(side_effect=[
            dict(status="ok", control_owner=True, target_encoder_rate=0, motor_enable=0, motor_pwm=0,
                 count=count, measured_encoder_rate=rate)
            for count, rate in ((100, 400), (120, 0), (121, 0), (121, 0), (121, 0))
        ])
        with patch("mapped_course.time.monotonic", side_effect=(0, 0, .04, .08, .20)), patch("mapped_course.time.sleep"):
            runner.halt(hold_steering=True)
        messages = [call.args[0] for call in runner.control.sock.sendall.call_args_list]
        self.assertEqual([message["steering"] for message in messages], [.4, .4, .4, .4, 0])
        self.assertEqual([message["target_encoder_rate"] for message in messages], [0, 0, 0, 0, 0])
        self.assertEqual(runner.on_state.call_count, 5)

    def test_short_forward_departure_requires_measured_stopping_distance(self):
        end = Pose(100, 0, 0)
        path = [Primitive(end, 100, 0)]
        for rate in (530, 1100):
            with self.subTest(rate=rate), patch("mapped_course.record"):
                runner = FieldRun.__new__(FieldRun)
                runner.pose = Pose(0, 0, 0)
                runner.radii = TURN_RADII
                runner.previous_steer = 0
                runner.passage = Waypoint(end.x, end.y, end.yaw, radius=1)
                runner.next_scan = Mock(return_value=(np.empty((0, 2)), {"measured_encoder_rate": rate}, time.monotonic()+1))
                runner.feasible = Mock(side_effect=lambda points, sweep, steer, margin: sweep <= 55)
                runner.drive = Mock(side_effect=lambda *args: setattr(runner, "pose", end))
                runner.halt = Mock()

                if rate == 530:
                    runner.follow(path)
                    runner.drive.assert_called_once()
                else:
                    with self.assertRaises(TrialBlocked):
                        runner.follow(path)
                    runner.drive.assert_not_called()
                runner.halt.assert_called_once()

    def test_controller_rejoins_only_along_a_verified_forward_arc(self):
        end = move(self.pose, 900, 0)
        path = [Primitive(end, 900, 0)]
        wall = np.column_stack((np.full(29, 205), np.arange(-140, 145, 10)))
        empty = np.empty((0, 2))
        for offset, cloud, can_rejoin in ((44, empty, True), (44, wall, False), (75, empty, False)):
            with self.subTest(offset=offset, can_rejoin=can_rejoin), patch("mapped_course.record"):
                runner = FieldRun.__new__(FieldRun)
                runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
                runner.previous_steer = 0
                runner.passage = Waypoint(end.x, end.y, end.yaw, radius=26)
                deadline = time.monotonic() + 1

                read = Mock(side_effect=[(cloud, {"measured_encoder_rate": 530}, deadline), None])
                def next_scan(_deadline):
                    result = read(_deadline)
                    if result is not None:
                        runner.pose = Pose(self.pose.x, offset, 0)
                    return result

                runner.next_scan = next_scan
                runner.drive, runner.halt = Mock(), Mock()
                with self.assertRaisesRegex(TrialBlocked, "timed out" if can_rejoin else "Tracking diverged"):
                    runner.follow(path)
                if can_rejoin:
                    self.assertGreater(runner.drive.call_args.args[0], 0)
                    self.assertEqual(runner.drive.call_args.args[1], 530)
                else:
                    runner.drive.assert_not_called()
                runner.halt.assert_called_once()

    def test_short_path_can_finish_while_waiting_only_with_a_clear_braking_arc(self):
        end = move(self.pose, 52, 0)
        path = [Primitive(end, 52, 0)]
        for blocked in (False, True):
            with self.subTest(blocked=blocked), patch("mapped_course.record"):
                runner = FieldRun.__new__(FieldRun)
                runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
                runner.previous_steer = 0
                runner.passage = Waypoint(end.x, end.y, end.yaw, radius=12)
                rate = 0
                until = time.monotonic() + 1

                def fresh_scan(_deadline):
                    runner.pose = move(runner.pose, rate / (10 * COUNTS_PER_MM), 0)
                    points = np.array([(150, 0)]) if blocked else np.empty((0, 2))
                    return points, {"measured_encoder_rate": rate}, until

                def drive(_steer, requested, _valid):
                    nonlocal rate
                    rate = requested

                runner.next_scan, runner.drive, runner.halt = fresh_scan, Mock(side_effect=drive), Mock()
                if blocked:
                    with self.assertRaisesRegex(TrialBlocked, "Live clearance requires a new forward path"):
                        runner.follow(path, continuation=Mock(return_value=None), deadline=until)
                    runner.drive.assert_not_called()
                else:
                    self.assertEqual(runner.follow(path, continuation=Mock(return_value=None), deadline=until),
                                     "Waiting for the next verified route at the waypoint")
                    self.assertTrue(runner.passage.reached(runner.pose))
                    self.assertEqual({call.args[1] for call in runner.drive.call_args_list}, {530})
                runner.halt.assert_called_once()

    def test_verified_finish_stops_before_refreshing_motor_command(self):
        target = move(self.pose, 300, 0)
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
        runner.passage = Waypoint(target.x, target.y, target.yaw)
        state = {"measured_encoder_rate": 530, "count": 850}
        runner.next_scan = Mock(return_value=(np.empty((0, 2)), state, time.monotonic() + .16))
        runner.drive, runner.halt = Mock(), Mock()
        finish = Mock(return_value=np.bool_(True))
        self.assertIsNone(runner.follow([Primitive(target, 300, 0)], on_progress=finish))
        finish.assert_called_once_with(self.pose, state)
        runner.drive.assert_not_called()
        runner.halt.assert_called_once_with(hold_steering=True)
        runner.next_scan.reset_mock()
        self.assertIsNone(runner.follow([Primitive(target, 300, 0)], on_progress=finish,
                                       origin=self.pose, initial_scan=runner.next_scan.return_value))
        runner.next_scan.assert_not_called()

    def test_speed_calibration_rejects_a_changed_chassis_and_unmeasured_rates(self):
        with TemporaryDirectory() as directory:
            chassis = Path(directory) / "chassis.ini"
            chassis.write_bytes(b"[drive.pid]\nkp = 0.5\n")
            profile = Path(directory) / "speed.json"
            profile.write_text(json.dumps({"chassis_sha256": sha256(chassis.read_bytes()).hexdigest(), "bands": [
                {"target_cnt_s": 800, "peak_cnt_s": 900, "coast_mm": 28, "min_turn_radius_mm": 240},
                {"target_cnt_s": 2000, "peak_cnt_s": 2200, "coast_mm": 65, "min_turn_radius_mm": 500},
            ]}), encoding="utf-8")
            calibration = SpeedCalibration.load(profile, chassis, 5000)
            self.assertEqual(calibration.bands[-1].curvature, 1 / 2500)
            self.assertEqual(SpeedCalibration.load(profile, chassis, 5000, mapped_line=True).bands[-1].curvature,
                             1 / 500)
            with self.assertRaisesRegex(ValueError, "outside the measured calibration"):
                calibration.current_limits(2300, 2000)
            data = json.loads(profile.read_text(encoding="utf-8"))
            data["bands"].append({"target_cnt_s": 3750, "peak_cnt_s": 4000, "coast_mm": 150, "min_turn_radius_mm": 900})
            profile.write_text(json.dumps(data), encoding="utf-8")
            self.assertEqual(SpeedCalibration.load(profile, chassis, 5000, mapped_line=True).bands[-1].target, 3750)
            with self.assertRaisesRegex(ValueError, "Invalid measured speed band"):
                SpeedCalibration.load(profile, chassis, 3500, mapped_line=True)
            with self.assertRaisesRegex(ValueError, "Invalid measured speed band"):
                SpeedCalibration.load(profile, chassis, 5000)
            chassis.write_bytes(b"[drive.pid]\nkp = 0.8\n")
            with self.assertRaisesRegex(ValueError, "settings changed"):
                calibration.check_chassis()
            with self.assertRaisesRegex(ValueError, "different chassis settings"):
                SpeedCalibration.load(profile, chassis, 5000)

    def test_measured_speed_bands_slow_before_a_turn_and_respect_live_clearance(self):
        calibration = SpeedCalibration((SpeedBand(800, 900, 28, 1/240), SpeedBand(1250, 1350, 45, 1/500),
                                        SpeedBand(2000, 2200, 65, 1/2500)))
        turn_start = move(self.pose, 600, 0)
        turn_end = move(turn_start, 160, .68)
        finish = move(turn_end, 270, 0)
        path = [Primitive(turn_start, 600, 0), Primitive(turn_end, 160, .68), Primitive(finish, 270, 0)]
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
        runner.registration_error_mm, runner.previous_steer = 3, 0
        runner.passage = Waypoint(finish.x, finish.y, finish.yaw, radius=26)
        target = measured = 0
        commands = []

        def fresh_scan(_deadline):
            nonlocal measured
            measured += max(-450, min(450, target-measured))
            runner.pose = move(runner.pose, measured / (10 * COUNTS_PER_MM), runner.previous_steer)
            return np.empty((0, 2)), {"measured_encoder_rate": measured, "target_encoder_rate": target}, time.monotonic()+.16

        def drive(steer, request, _valid):
            nonlocal target
            target = request
            runner.previous_steer = steer
            commands.append((runner.pose.x, request))

        runner.next_scan, runner.drive, runner.halt = fresh_scan, drive, Mock()
        with patch("mapped_course.record"):
            runner.follow(path, speed_calibration=calibration)
        prefix = [(x, rate) for x, rate in commands if x < turn_start.x]
        self.assertEqual({rate for _, rate in prefix}, {800, 1250, 2000})
        self.assertLess(max(x for x, rate in prefix if rate == 2000), turn_start.x-calibration.bands[-1].stopping)
        runner.halt.assert_called_once()

        straight_end = move(self.pose, 900, 0)
        straight = [Primitive(straight_end, 900, 0)]
        for error, hits, running, full, expected in (
            (24, [], 0, True, 1250), (3, [(190, 0)], 0, True, 800),
            (3, [(190, 0)], 2000, True, 0), (3, [], 0, False, 800),
        ):
            with self.subTest(error=error, hits=hits, running=running, full=full), patch("mapped_course.record"):
                runner.pose, runner.registration_error_mm, runner.previous_steer = self.pose, error, 0
                runner.registration_full_support = full
                runner.passage = Waypoint(straight_end.x, straight_end.y, straight_end.yaw, radius=26)
                telemetry = {"measured_encoder_rate": running, "target_encoder_rate": running}
                runner.next_scan = Mock(side_effect=[(np.asarray(hits).reshape(-1, 2), telemetry, time.monotonic()+.16), None])
                runner.drive, runner.halt = Mock(), Mock()
                with self.assertRaisesRegex(TrialBlocked, "timed out" if expected else "clear braking arc"):
                    runner.follow(straight, speed_calibration=calibration)
                if expected:
                    self.assertEqual(runner.drive.call_args.args[1], expected)
                else:
                    runner.drive.assert_not_called()
                runner.halt.assert_called_once()

        # A mapped obstruction beyond the first braking arc still rules out accelerating toward it.
        occupied = self.grid.occupied.copy()
        x, y, _ = self.grid.index(Pose(340, 0, 0))
        occupied[y, x] = True
        runner.grid = Map(self.grid.free, occupied, self.grid.origin)
        runner.pose, runner.registration_error_mm, runner.previous_steer = self.pose, 3, 0
        runner.registration_full_support = True
        runner.next_scan = Mock(side_effect=[(np.empty((0, 2)), {"measured_encoder_rate": 0, "target_encoder_rate": 0},
                                                  time.monotonic()+.16), None])
        runner.drive, runner.halt = Mock(), Mock()
        with patch("mapped_course.record"), self.assertRaisesRegex(TrialBlocked, "timed out"):
            runner.follow(straight, speed_calibration=calibration)
        self.assertEqual(runner.drive.call_args.args[1], 1250)


if __name__ == "__main__":
    unittest.main()
