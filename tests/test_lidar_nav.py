import importlib.util
from dataclasses import replace
from hashlib import sha256
import json
import math
from pathlib import Path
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

    from course_map import CELL_MM, TURN_RADII, Map, Pose, Primitive, Registration, move, plan, scan_points
    from course_route import CourseGate, CourseRoute
    from course_speed import SpeedBand, SpeedCalibration
    from course_trial import TrialBlocked
    from lidar_nav import (CourseContinuation, CourseEvidence, Lap, MapPreview, Waypoint, forward_sweep, get_plan,
                           live_path_clear, plan_course_window, refresh_saved_clearance)
    from mapped_course import COUNTS_PER_MM, FORWARD_COAST_MM, FieldRun, check_reverse_sweep


class StraightGoals:
    direction = 1
    heading = 0

    def __init__(self, *goals):
        self.goals = goals

    def candidates(self, pose, radii):
        return ((goal, False) for goal in self.goals)


@unittest.skipUnless(HAS_VISION_LIBRARIES, "LiDAR navigation requires OpenCV and NumPy")
class LidarNavigationTest(unittest.TestCase):
    def setUp(self):
        self.grid = Map(np.ones((120, 120), bool), np.zeros((120, 120), bool), (-1200, -1200))
        self.pose = Pose(-95, 0, 0)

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

    def test_plan_can_choose_another_steer_for_a_live_obstacle(self):
        points = np.array([(140, -137)])
        goal = Waypoint(155, 0, 0, radius=48)

        target, _, path = get_plan(self.grid, self.pose, StraightGoals(goal), TURN_RADII, points)

        first = path[0]
        self.assertLess(first.steer, 0)
        self.assertFalse(forward_sweep(self.grid, self.pose, TURN_RADII, points, first.travel, 0))
        self.assertTrue(forward_sweep(self.grid, self.pose, TURN_RADII, points, first.travel, first.steer))
        self.assertTrue(target.reached(path[-1].end))

    def test_live_returns_in_parked_margin_block_departure(self):
        points = np.array([(-48, 134)])
        goals = StraightGoals(Waypoint(580, 30, 0), Waypoint(140, 0, 0))

        with self.assertRaises(TrialBlocked):
            get_plan(self.grid, self.pose, goals, TURN_RADII, points)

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

    def test_map_checkpoint_includes_measured_speed_stops_and_whole_lap_time(self):
        pose = Pose(0, 0, 0)
        evidence = CourseEvidence(np.full((6, 6), -1, dtype=np.int8), (0, 0))
        preview = MapPreview(evidence, Lap(pose, 0, 1))
        state = {"status": "ok", "target_encoder_rate": 0, "measured_encoder_rate": 0}
        now = 100.
        with TemporaryDirectory() as directory, patch("lidar_nav.time.monotonic", side_effect=lambda: now):
            preview.live_path = Path(directory) / "live.json"
            preview.saved_path = Path(directory) / "saved.json"
            preview.start_run(state, whole_lap=True)
            now = 100.05
            preview.sample_chassis(dict(state, target_encoder_rate=530, measured_encoder_rate=250))
            now = 100.10
            preview.sample_chassis(dict(state, target_encoder_rate=530, measured_encoder_rate=500))
            now = 100.13
            preview.sample_chassis(dict(state, target_encoder_rate=530, measured_encoder_rate=800))
            now = 100.17
            preview.sample_chassis(dict(state, target_encoder_rate=530, measured_encoder_rate=620))
            now = 100.30
            preview.sample_chassis(dict(state, target_encoder_rate=530, measured_encoder_rate=620))
            now = 101.
            preview.note_stop("waypoint", moved=True)
            preview.note_stop("replan", "Live clearance changed", moved=True)
            preview.note_stop("blocked", "No verified departure", moved=False)
            now = 103.50
            preview.crossed_lap()
            now = 103.90
            preview.sample_chassis(state, force=True)
            preview.finish_run(completed=True)
            now = 105.
            preview.status = "lap_completed"
            preview.publish(pose, checkpoint=True)
            data = json.loads(preview.saved_path.read_text(encoding="utf-8"))
        self.assertEqual(data["run"]["speed"], [[0, 0, 0], [50, 530, 250], [130, 530, 800], [300, 530, 620], [3900, 0, 0]])
        self.assertEqual(data["run"]["peak_cnt_s"], 800)
        self.assertEqual(data["run"]["stops"], {"planned": 1, "protection": 1})
        self.assertEqual(data["run"]["last_stop"], {"kind": "blocked", "reason": "No verified departure", "elapsed_ms": 1000})
        self.assertEqual((data["run"]["elapsed_ms"], data["run"]["lap_ms"]), (3900, 3500))

    def test_completing_a_resumed_trace_does_not_report_a_whole_lap_time(self):
        pose = Pose(0, 0, 0)
        evidence = CourseEvidence(np.full((6, 6), -1, dtype=np.int8), (0, 0))
        preview = MapPreview(evidence, Lap(pose, 0, 1))
        preview.start_run({"status": "ok", "target_encoder_rate": 0, "measured_encoder_rate": 0}, whole_lap=False)
        preview.crossed_lap()
        preview.finish_run(completed=True)
        self.assertIsNone(preview.lap_ms)

    def test_clear_straight_can_use_far_goal(self):
        points = np.array([(800, 500)])
        far = Waypoint(580, 30, 0)
        goals = StraightGoals(far, Waypoint(140, 0, 0))

        target, _, path = get_plan(self.grid, self.pose, goals, TURN_RADII, points)

        self.assertEqual(target, far)
        self.assertGreater(sum(step.travel for step in path), 650)
        self.assertTrue(target.reached(path[-1].end))

    def test_saved_route_requires_a_full_winding_and_start_line_crossing(self):
        home = Pose(0, 0, 0)
        trace = np.array([(0, 0, 0), (1300, 0, 0), (1300, 1400, math.pi/2),
                          (0, 1400, math.pi), (0, 0, 0)])
        route = CourseRoute(trace, home, 1)
        finish = Pose(100, 0, 0)
        self.assertFalse(route.done(finish, trace))
        self.assertFalse(route.advance(finish))
        for gate in route.gates:
            self.assertTrue(route.advance(gate.pose))

        self.assertFalse(route.done(finish, [(0, 0, 0), (75, 0, 0), (100, 0, 0)]))
        self.assertFalse(route.done(Pose(-100, 0, 0), trace))
        self.assertTrue(route.done(finish, trace))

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

    def test_saved_window_keeps_motion_across_observed_gates(self):
        route = SimpleNamespace(index=0, gates=(CourseGate(Pose(240, 0, 0)), CourseGate(Pose(540, 0, 0)),
                                                CourseGate(Pose(840, 0, 0), finish=True)))
        scan = np.empty((0, 2))
        runner = FieldRun.__new__(FieldRun)
        runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
        runner.previous_steer = 0
        until = time.monotonic() + 5
        window = plan_course_window(self.grid, self.pose, route.gates, 0, TURN_RADII, scan, until, gate_count=3)
        runner.passage = window.target
        steering, rate = 0.0, 0.0
        crossed = []

        def fresh_scan(_deadline):
            runner.pose = move(runner.pose, rate / (10 * COUNTS_PER_MM), steering)
            return scan, {"measured_encoder_rate": rate}, until + 1

        def drive(steer, target, valid_until):
            nonlocal steering, rate
            self.assertLessEqual(valid_until, until)
            steering, rate = steer, target

        def observe(pose, _state):
            if CourseRoute.advance(route, pose):
                self.assertGreater(rate, 0)
                crossed.append(route.index)

        runner.next_scan, runner.drive, runner.halt = fresh_scan, drive, Mock()
        with patch("mapped_course.record"):
            runner.follow(window.path, deadline=until, on_progress=observe)

        self.assertEqual(crossed, [1, 2, 3])
        runner.halt.assert_called_once()

    def test_a_route_to_a_later_gate_cannot_skip_the_first_gate(self):
        gates = (CourseGate(Pose(250, 1700, 0)), CourseGate(Pose(540, 0, 0), finish=True))
        with patch("lidar_nav.plan_course_gate", side_effect=TrialBlocked("First gate is unreachable")):
            with self.assertRaisesRegex(TrialBlocked, "First gate is unreachable"):
                plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, np.empty((0, 2)),
                                   time.monotonic() + 2, gate_count=2)

    def test_a_straight_finish_still_requires_the_offset_checkpoint(self):
        gates = (CourseGate(Pose(485, -275, -.1)), CourseGate(Pose(925, 0, 0), finish=True))
        window = plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, np.empty((0, 2)),
                                    time.monotonic() + 5, gate_count=2)

        self.assertEqual(window.next_gate, 2)
        self.assertTrue(gates[-1].contains(window.path[-1].end))
        self.assertLess(min(step.end.y for step in window.path), -70)

    def test_rolling_window_plans_around_live_obstacle_missing_from_saved_map(self):
        gates = (CourseGate(Pose(490, -110, 0)), CourseGate(Pose(890, 0, 0), finish=True))
        live = np.array([(305, y) for y in range(-30, 31, 12)])
        path = plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, live,
                                  time.monotonic() + 5, gate_count=2)

        self.assertGreaterEqual(path.next_gate, 1)
        self.assertTrue(live_path_clear(live, self.pose, path.path, TURN_RADII))
        self.assertGreater(max(abs(step.end.y) for step in path.path), 140)
        self.assertFalse(self.grid.occupied.any())

    def test_local_plan_explores_the_detour_before_entering_the_short_approach(self):
        near = Waypoint(300, 0, 0)
        beyond = Waypoint(710, 235, 0)
        live = np.array([(535, y) for y in range(-30, 31, 10)])

        target, corner, path = get_plan(self.grid, self.pose, StraightGoals(near, beyond), TURN_RADII, live)

        self.assertEqual(target, beyond)
        self.assertFalse(corner)
        self.assertTrue(live_path_clear(live, self.pose, path, TURN_RADII))
        self.assertTrue(beyond.reached(path[-1].end))

    def test_a_verified_first_gate_can_be_followed_while_the_next_is_unavailable(self):
        gates = (CourseGate(Pose(250, 0, 0)), CourseGate(Pose(540, 1700, 0), finish=True))
        pose = Pose(self.pose.x, self.pose.y, np.float64(self.pose.yaw))
        with patch("lidar_nav.plan_course_gate", side_effect=TrialBlocked("Fallback is unavailable")):
            window = plan_course_window(self.grid, pose, gates, 0, TURN_RADII, np.empty((0, 2)),
                                        time.monotonic() + 3, gate_count=2)
        self.assertEqual(window.next_gate, 1)
        self.assertTrue(gates[0].contains(window.path[-1].end))
        self.assertEqual(json.dumps(window.corner), "false")

    def test_rolling_path_joins_while_driving_or_stops_within_its_checked_prefix(self):
        gates = (CourseGate(Pose(240, 0, 0)), CourseGate(Pose(540, 0, 0)), CourseGate(Pose(840, 0, 0), finish=True))
        scan = np.empty((0, 2))
        for condition, reason in (
            ("ready", ""), ("late", ""),
            ("bad_seam", "does not join the verified endpoint"), ("lidar_lost", "LiDAR sweeps timed out"),
        ):
            with self.subTest(condition=condition), patch("mapped_course.record"), patch("lidar_nav.record"):
                runner = FieldRun.__new__(FieldRun)
                runner.pose, runner.grid, runner.radii = self.pose, self.grid, TURN_RADII
                runner.previous_steer = 0
                until = time.monotonic() + 5
                window = plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, scan, until, gate_count=1)
                runner.passage = window.target
                rate, sweeps = 0.0, 0

                def fresh_scan(_deadline):
                    nonlocal sweeps
                    sweeps += 1
                    if condition == "lidar_lost" and sweeps == 7:
                        return None
                    runner.pose = move(runner.pose, rate / (10 * COUNTS_PER_MM), 0)
                    return scan, {"measured_encoder_rate": rate}, until

                def drive(_steer, rate_command, _valid):
                    nonlocal rate
                    rate = rate_command

                def submit(fn, *args, **kwargs):
                    result = fn(*args, **kwargs)
                    if condition == "bad_seam":
                        result = replace(result, start=self.pose)
                    return Mock(done=lambda: condition == "bad_seam" or (condition == "ready" and sweeps >= 8),
                                result=Mock(return_value=result))

                planner, appended = Mock(), Mock()
                planner.submit.side_effect = submit
                rolling = CourseContinuation(planner, self.grid, gates, TURN_RADII, window, until, appended)
                rolling.prefetch(self.pose, scan)
                runner.next_scan, runner.drive, runner.halt = fresh_scan, Mock(side_effect=drive), Mock()

                if condition == "ready":
                    runner.follow(window.path, continuation=rolling)
                    appended.assert_called_once()
                    self.assertGreater(runner.pose.x, 750)
                elif condition == "late":
                    self.assertEqual(runner.follow(window.path, continuation=rolling),
                                     "Waiting for the next verified route at the waypoint")
                    self.assertTrue(window.target.reached(runner.pose))
                    self.assertLess(runner.pose.x + FORWARD_COAST_MM, window.path[-1].end.x + 85)
                    appended.assert_not_called()
                else:
                    with self.assertRaisesRegex(TrialBlocked, reason):
                        runner.follow(window.path, continuation=rolling)
                    appended.assert_not_called()
                    self.assertLess(runner.pose.x + (FORWARD_COAST_MM if rate else 0), window.path[-1].end.x)
                if condition == "bad_seam":
                    runner.drive.assert_not_called()
                else:
                    runner.drive.assert_called()
                runner.halt.assert_called_once()

    def test_queued_route_extension_expires_during_its_own_planning_window(self):
        gates = (CourseGate(Pose(240, 0, 0)), CourseGate(Pose(540, 0, 0), finish=True))
        points = np.empty((0, 2))
        window = plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, points,
                                    time.monotonic() + 3, gate_count=1)
        planner = Mock()
        for lap_deadline, expected in ((220.0, 104.0), (102.0, 102.0)):
            rolling = CourseContinuation(planner, self.grid, gates, TURN_RADII, window, lap_deadline)
            with patch("lidar_nav.time.monotonic", return_value=100.0):
                rolling.prefetch(self.pose, points)
            self.assertEqual(planner.submit.call_args.args[-1], expected)

    def test_rolling_route_retries_once_with_a_new_scan_while_prefix_remains(self):
        gates = (CourseGate(Pose(690, 0, 0)), CourseGate(Pose(970, 0, 0), finish=True))
        points = np.empty((0, 2))
        deadline = time.monotonic()+5
        window = plan_course_window(self.grid, self.pose, gates, 0, TURN_RADII, points, deadline, gate_count=1)
        planner = Mock()
        planner.submit.return_value = Mock(done=lambda: True)
        planner.submit.return_value.result.side_effect = TrialBlocked("The route planning deadline expired")
        rolling = CourseContinuation(planner, self.grid, gates, TURN_RADII, window, deadline)
        newer = np.array([[1000, 130]])
        with patch("lidar_nav.record"):
            self.assertIsNone(rolling(self.pose, points))
            self.assertIsNone(rolling(self.pose, newer))
            self.assertIsNone(rolling(self.pose, newer))
        self.assertEqual(planner.submit.call_count, 2)
        np.testing.assert_allclose(planner.submit.call_args.args[-2], [[1000 + self.pose.x-window.path[-1].end.x, 130]])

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
        finish = Mock(return_value=True)
        self.assertIsNone(runner.follow([Primitive(target, 300, 0)], on_progress=finish))
        finish.assert_called_once_with(self.pose, state)
        runner.drive.assert_not_called()
        runner.halt.assert_called_once_with(hold_steering=True)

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
            with self.assertRaisesRegex(ValueError, "outside the measured calibration"):
                calibration.current_limits(2300, 2000)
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

    def test_saved_parking_cell_clears_only_with_consistent_fresh_sweeps(self):
        angle = np.linspace(0, math.tau, 144, endpoint=False)
        stale_hit = np.array([-48, 134])
        clear = np.vstack((800 * np.column_stack((np.cos(angle), np.sin(angle))), stale_hit * 5))
        blocked = np.vstack((clear, stale_hit))
        parked = {"status": "ok", "count": 100, "motor_enable": 0, "motor_pwm": 0,
                  "measured_encoder_rate": 0, "target_encoder_rate": 0}
        for interrupted in (False, True):
            with self.subTest(interrupted=interrupted):
                evidence = CourseEvidence()
                evidence.observe(self.pose, [clear, clear])
                x, y = np.rint((stale_hit - evidence.origin) / CELL_MM).astype(int)
                evidence.values[y, x] = 12
                runner = FieldRun.__new__(FieldRun)
                runner.pose, runner.radii = self.pose, TURN_RADII
                runner.grid = evidence.grid()
                self.assertFalse(runner.grid.clear(self.pose))
                fresh = (clear, parked, 1)
                runner.next_scan = Mock(return_value=fresh)

                if interrupted:
                    runner.next_scan.side_effect = [fresh] * 12 + [(blocked, parked, 1)]
                    with self.assertRaisesRegex(TrialBlocked, "Live LiDAR blocks the parked footprint"):
                        refresh_saved_clearance(runner, evidence, parked, time.monotonic()+5)
                    self.assertEqual(evidence.values[y, x], 12)
                    self.assertFalse(runner.grid.clear(self.pose))
                else:
                    _, _, grid = refresh_saved_clearance(runner, evidence, parked, time.monotonic()+5)
                    self.assertLess(evidence.values[y, x], 0)
                    self.assertTrue(grid.clear(self.pose))
                    self.assertGreaterEqual(runner.next_scan.call_count, 24)
                self.assertEqual(runner.pose, self.pose)


if __name__ == "__main__":
    unittest.main()
