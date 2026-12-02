#!/usr/bin/env python3
"""Execute one mapped pillar passage with at most one reserved reverse stroke."""

from __future__ import annotations

import argparse
from bisect import bisect_right
from configparser import ConfigParser
import json
import math
from pathlib import Path
from statistics import median
import time

import numpy as np

from course_map import (ARC_SAMPLE_MM, AXLE_TO_LIDAR, BODY_MM, REVERSE_RADII, TURN_RADII, Goal, Map, ParkingSpot, Passage,
                        Pose, Registration, move, plan, scan_points, yaw_delta)
from course_speed import (COUNTS_PER_MM, FORWARD_COAST_MM, FORWARD_STOP_MM, SpeedCalibration, curvature, route_curvature,
                          stopping_distance)
from course_trial import TrialBlocked, fetch_scan, stationary, steering_request

FORWARD_RATE = 530
FORWARD_LOOKAHEAD_MM = 55
TRACK_SAMPLE_MM = 9
TRACK_LIMIT_MM = 32
TRACK_REJOIN_MM = 65
TRACK_REJOIN_LOOKAHEAD_MM = 115
LIVE_CLEARANCE_MM = 8
REVERSE_RATE = 820
REVERSE_COMMAND_S = 0.65
REVERSE_DISTANCE_MM = 135
# The measured planning and chassis reply maxima total 29 ms on the board.
DRIVE_RESERVE_S = .035


def record(event: str, **values) -> None:
    print(json.dumps({"event": event, **values}), flush=True)


def live_arc_clear(points: np.ndarray, length: float, steer: float, radii, *, margin: float = 0) -> bool:
    start = Pose(-AXLE_TO_LIDAR, 0, 0)
    rear, front, side = BODY_MM
    for sample in np.linspace(0, length, max(7, math.ceil(abs(length)/ARC_SAMPLE_MM) + 1)):
        pose = move(start, sample, steer, radii)
        x, y, angle = pose.lidar()
        a, b = math.cos(angle), math.sin(angle)
        shifted = points - (x, y)
        along = a * shifted[:, 0] + b * shifted[:, 1]
        across = -b * shifted[:, 0] + a * shifted[:, 1]
        inside = ((rear - AXLE_TO_LIDAR - margin <= along) & (along <= front - AXLE_TO_LIDAR + margin)
                  & (np.abs(across) <= side + margin))
        if inside.any():
            return False
    return True


def live_corridor_clear(points, pose, ahead, margin):
    x, y, heading = pose.lidar()
    a, b = math.cos(heading), math.sin(heading)
    px, py = points.T
    world_x, world_y = x + a * px - b * py, y + b * px + a * py
    rear, front, half_width = BODY_MM
    for sample in ahead:
        a, b = math.cos(sample.yaw), math.sin(sample.yaw)
        dx, dy = world_x - sample.x, world_y - sample.y
        along, across = a * dx + b * dy, -b * dx + a * dy
        if ((along >= rear - margin) & (along <= front + margin) & (np.abs(across) <= half_width + margin)).any():
            return False
    return True


def choose_path(grid: Map, pose: Pose, passage: Goal, reverse_mm: int, radii=TURN_RADII):
    steps = (80, 64, 48, 32) if reverse_mm else (52, 48, 64, 36, 80)
    for step in steps:
        path, _ = plan(grid, pose, passage, reverse_mm=reverse_mm, step_mm=step, radii=radii)
        if path:
            return path
    raise TrialBlocked("No complete mapped route at the current pose")


def verify_reverse_exit(grid: Map, start: Pose, passage: Goal, primitive, radii, *, brake_mm: int = 9) -> None:
    # Both brake travel and the measured curvature vary between strokes.
    stops = (primitive.travel + 12, primitive.travel - brake_mm)
    if brake_mm > 9:
        stops += (primitive.travel - brake_mm / 2,)
    for scale in (.9, 1.0, 1.12):
        reverse_radii = tuple(radius * scale for radius in REVERSE_RADII)
        for travel in stops:
            if not grid.arc_clear(start, travel, primitive.steer, passage, reverse_radii):
                raise TrialBlocked("Reverse stopping envelope intersects the map")
            stopped = move(start, travel, primitive.steer, reverse_radii)
            choose_path(grid, stopped, passage, 0, (radii[0] + 15, radii[1] + 20))


def check_reverse_sweep(grid: Map, start: Pose, target: Goal, primitive, points, brake_mm: int,
                        *, margin: float = 0) -> None:
    if not (points[:, 0] < -AXLE_TO_LIDAR).any():
        raise TrialBlocked("A reverse path requires live rear clearance")
    for scale in (.86, 1.0, 1.23):
        radii = tuple(radius * scale for radius in REVERSE_RADII)
        travel = primitive.travel - brake_mm
        if not grid.arc_clear(start, travel, primitive.steer, target, radii):
            raise TrialBlocked("Full reverse sweep is blocked on the map")
        if not live_arc_clear(points, travel, primitive.steer, radii, margin=margin):
            raise TrialBlocked("Live LiDAR blocks the reverse sweep")


class FieldRun:
    registration_full_support = True
    registration_valid = True
    scan = None
    on_event = None
    motion_recorded = False
    drive_until = -math.inf
    recovered_drive_by = math.inf

    def __init__(self, grid: Map, passage: Goal | None, radii=TURN_RADII, *,
                 on_pose=None, on_state=None, on_event=None):
        from a733_chassis_ws import DEFAULT_CONFIG, FIELD_CONTROL_PRIORITY, daemon_request, reply_json
        from bev_segmentation import DEFAULT_MAX_TARGET_CNT_S, DEFAULT_WS_URL, VehicleIO, ws_frame, ws_recv

        self.grid, self.passage = grid, passage
        self.registration = Registration(grid)
        self.control = VehicleIO(control_priority=FIELD_CONTROL_PRIORITY)
        self._read_state = lambda: json.loads(reply_json(daemon_request("state")))
        self.ws_frame, self.ws_recv = ws_frame, ws_recv
        self.pose = Pose(-AXLE_TO_LIDAR, 0, 0)
        self.on_pose = on_pose
        self.on_state = on_state
        self.on_event = on_event
        self.radii = radii
        self.seq = -1
        self.count = 0
        self.previous_steer = 0.0
        self.registration_error_mm = math.inf
        self.initial = self.state()
        self.claimed = False
        if self.control.config.get("websocket_url", DEFAULT_WS_URL) != DEFAULT_WS_URL:
            raise TrialBlocked("Mapped trials require the local chassis endpoint")
        self.max_rate = float(self.control.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S))
        if not math.isfinite(self.max_rate) or self.max_rate < REVERSE_RATE:
            raise TrialBlocked("Configured encoder rate is below the trial rate")
        config = ConfigParser(interpolation=None)
        config.read(DEFAULT_CONFIG)
        servo = config["pwm.steering"]
        self.steering_limits = {
            "gamma": servo.getfloat("steering_gamma"), "left_raw": servo.getfloat("steering_left_limit"),
            "right_raw": servo.getfloat("steering_right_limit"), "reverse": servo.getboolean("steering_direction_revert"),
        }

    def state(self) -> dict:
        state = self._read_state()
        if self.on_state is not None:
            self.on_state(state)
        return state

    def next_scan(self, deadline: float, *, require_clear: bool = True,
                  parked_reference: tuple[Pose, int] | None = None,
                  allow_unlocalized: bool = False) -> tuple[np.ndarray, dict, float] | None:
        registration_failed = False
        while time.monotonic() < deadline:
            scan, valid_until = fetch_scan(self.seq)
            if not scan:
                time.sleep(.012)
                continue
            course = self.passage is None or isinstance(self.passage, ParkingSpot)
            if course and scan["course"].get("fov_deg") != 180:
                raise TrialBlocked("LiDAR navigation requires the calibrated front 180-degree scan")
            observed_ns = time.monotonic_ns()
            self.seq = scan["sequence"]
            state = self.state()
            for field in ("aux_button_seq", "aux_sensor_done_seq"):
                if state[field] != self.initial[field]:
                    raise TrialBlocked("A local stop input changed")
            rate = float(state["measured_encoder_rate"]) / COUNTS_PER_MM
            delta = (state["count"] - self.count) / COUNTS_PER_MM
            radii = REVERSE_RADII if delta < 0 or rate < 0 else self.radii
            anchored = parked_reference is not None and state["count"] == parked_reference[1] and stationary(state)
            guess = parked_reference[0] if anchored else move(self.pose, delta, self.previous_steer, radii)
            points = scan_points(scan, rate, self.previous_steer, radii)
            registration_started_ns = time.monotonic_ns()
            drive_limit = math.inf if stationary(state) else self.drive_until
            retry_until = min(deadline, valid_until, drive_limit) - DRIVE_RESERVE_S
            partial_view = course and self.scan is not None and not self.registration_full_support
            match = None
            if partial_view and time.monotonic() < retry_until:
                match = self.registration.track_visible_walls(points, guess, retry_until, course=scan["course"])
            recovered = match is not None
            if match is None:
                match = self.registration.locate(points, guess, constrain_motion=course)
            if match is None and course:
                if time.monotonic() < retry_until:
                    if self.scan is not None and not partial_view:
                        match = self.registration.track_visible_walls(points, guess, retry_until, course=scan["course"])
                    if match is None and time.monotonic() < retry_until:
                        match = self.registration.recover(points, guess, retry_until)
                    recovered = match is not None
            if self.on_event is not None:
                registration_finished_ns = time.monotonic_ns()
                pose = None if match is None else [match[0].x, match[0].y, match[0].yaw]
                self.on_event("scan", frame=scan, chassis=state, observed_ns=observed_ns,
                              registration_started_ns=registration_started_ns, registration_finished_ns=registration_finished_ns,
                              registration_residual_mm=None if match is None else match[1],
                              registration_recovered=recovered, pose=pose, guess=[guess.x, guess.y, guess.yaw],
                              previous_steer=self.previous_steer)
            self.registration_valid = match is not None
            if match is None:
                if not allow_unlocalized:
                    registration_failed = True
                    continue
                match = guess, math.inf
            if require_clear and (not self.grid.clear(match[0])
                                  or (self.passage is not None and not self.passage.allows(match[0]))):
                raise TrialBlocked("The localized footprint is blocked in the current map")
            self.pose, self.registration_error_mm = match
            self.registration_full_support = self.registration_valid and self.registration.full_support
            self.recovered_drive_by = min(valid_until, drive_limit) if recovered else math.inf
            self.count = state["count"]
            self.scan = scan
            if self.on_pose is not None and not anchored:
                self.on_pose(self.pose)
            return points, state, valid_until
        if registration_failed:
            raise TrialBlocked("Live LiDAR could not register to the map")
        return None

    def lock(self) -> None:
        self.control._connect()
        self.claimed = bool(self.control.state.get("control_owner"))
        if not self.claimed:
            raise TrialBlocked("Another operator holds the chassis lease")

    def halt(self, *, hold_steering: bool = False) -> None:
        self.drive_until = -math.inf
        self.recovered_drive_by = math.inf
        if not self.claimed or self.control.sock is None:
            return
        sock = self.control.sock

        def stop_motor(steering):
            frame = self.ws_frame({"steering": steering, "target_encoder_rate": 0})
            sent_ns = time.monotonic_ns()
            sock.sendall(frame)
            state = self.ws_recv(sock)
            ack_ns = time.monotonic_ns()
            if not state.get("control_owner") or state.get("target_encoder_rate") != 0:
                raise TrialBlocked("Chassis did not acknowledge zero output")
            if self.on_event is not None and self.motion_recorded:
                self.motion_recorded = False
                self.on_event("brake", sent_ns=sent_ns, ack_ns=ack_ns, count=state.get("count"), feedback=state)
            if self.on_state is not None:
                self.on_state(state)
            return state

        if hold_steering and self.previous_steer:
            steering = steering_request(self.previous_steer, **self.steering_limits)
            deadline = time.monotonic() + 1.5
            stopped_count, stopped_since = None, 0.0
            while True:
                state = stop_motor(steering)
                now = time.monotonic()
                if stationary(state):
                    if state["count"] != stopped_count:
                        stopped_count, stopped_since = state["count"], now
                    elif now - stopped_since >= .1:
                        break
                else:
                    stopped_count = None
                if now >= deadline:
                    raise TrialBlocked("Chassis did not come to a confirmed stop")
                time.sleep(.04)
        stop_motor(0)

    def release(self) -> None:
        try:
            if self.claimed and self.control.sock is not None:
                self.control.sock.sendall(self.ws_frame({"stop": True}))
                self.ws_recv(self.control.sock)
        finally:
            self.control.stop()
            self.claimed = False
            self.drive_until = -math.inf
            self.recovered_drive_by = math.inf

    def settle(self, *, initial: bool = False, require_clear: bool = True) -> tuple[np.ndarray, dict]:
        start = time.monotonic()
        deadline = start + (4 if initial else 2)
        reference = self.pose, self.count
        needed = 16 if initial else 5
        stable = []
        while time.monotonic() < deadline:
            result = self.next_scan(deadline, require_clear=require_clear, parked_reference=reference)
            if result is None:
                break
            points, state, _ = result
            if not stationary(state):
                stable.clear()
                continue
            if state["count"] != reference[1]:
                stable.clear()
                reference = self.pose, state["count"]
            stable.append(self.pose)
            stable = stable[-(needed + needed // 2):]
            if len(stable) >= needed:
                yaw = self.pose.yaw
                center = Pose(median(p.x for p in stable), median(p.y for p in stable),
                              yaw + median(yaw_delta(p.yaw, yaw) for p in stable))
                close = [math.hypot(p.x - center.x, p.y - center.y) <= 15
                         and abs(yaw_delta(p.yaw, center.yaw)) <= math.radians(2.5) for p in stable]
                if sum(close) >= needed and any(close[-3:]):
                    self.pose = center
                    record("map_pose", x=round(self.pose.x), y=round(self.pose.y),
                           yaw=round(math.degrees(self.pose.yaw), 1), count=state["count"])
                    self.previous_steer = 0.0
                    if self.on_event is not None:
                        self.on_event("parked", count=state["count"], chassis=state)
                    if self.on_pose is not None:
                        self.on_pose(self.pose)
                    return points, state
        raise TrialBlocked("The parked pose is unstable")

    def drive(self, steer: float, rate: float, valid_until: float) -> None:
        if time.monotonic() >= self.recovered_drive_by:
            raise TrialBlocked("Recovered LiDAR pose arrived too late to continue driving")
        request = steering_request(steer, **self.steering_limits)
        action = self.control.set_control(request, rate * 100 / self.max_rate, valid_until=valid_until)
        feedback = self.control.command_feedback
        if self.on_event is not None:
            self.on_event("command", sequence=self.seq, steer=steer, request_steer=request,
                          target_cnt_s=rate, deadline_ns=round(valid_until * 1_000_000_000),
                          sent_ns=self.control.command_sent_ns, ack_ns=self.control.command_ack_ns,
                          accepted=not action.expired and feedback is not None, feedback=feedback)
            self.motion_recorded |= not action.expired and feedback is not None and rate != 0
        if action.expired or self.control.command_feedback is None:
            raise TrialBlocked("Drive deadline expired or the control lease was revoked")
        self.drive_until = valid_until if rate > 0 else -math.inf
        if self.on_state is not None:
            self.on_state(self.control.command_feedback)
        self.previous_steer = steer

    def feasible(self, points, travel, steer, *, margin: float = 0) -> bool:
        radii = REVERSE_RADII if travel < 0 else self.radii
        return (self.grid.arc_clear(self.pose, travel, steer, self.passage, radii)
                and live_arc_clear(points, travel, steer, radii, margin=margin))

    def reverse(self, primitive, *, brake_mm: int = 9, max_seconds: float = REVERSE_COMMAND_S, margin: float = 0,
                before_drive=None) -> tuple[float, str | None]:
        if primitive.travel >= 0 or abs(primitive.travel) > REVERSE_DISTANCE_MM:
            raise TrialBlocked("Reverse primitive exceeds its distance budget")
        points, state = self.settle()
        length = abs(primitive.travel)
        check_reverse_sweep(self.grid, self.pose, self.passage, primitive, points, brake_mm, margin=margin)
        verify_reverse_exit(self.grid, self.pose, self.passage, primitive, self.radii, brake_mm=brake_mm)
        if before_drive is not None:
            before_drive()
        origin = state["count"]
        start = time.monotonic()
        duration = min(REVERSE_COMMAND_S, max_seconds)
        expires = start + duration
        actual = 0.0
        reason = None
        record("reverse_begin", planned_mm=length, maximum_command_s=duration)
        try:
            while time.monotonic() < expires:
                result = self.next_scan(min(expires, time.monotonic() + .145))
                if result is None:
                    reason = "Reverse command limit reached" if time.monotonic() >= expires else "LiDAR sweeps timed out"
                    break
                points, state, valid = result
                actual = (origin - state["count"]) / COUNTS_PER_MM
                if actual < -8:
                    raise TrialBlocked("The encoder did not follow reverse")
                if actual >= length - 9:
                    break
                longest = REVERSE_DISTANCE_MM if brake_mm > 9 else 78
                stopping_room = max(10, brake_mm)
                lookahead = min(longest, max(35, length + stopping_room - actual))
                if not self.feasible(points, -lookahead, primitive.steer, margin=margin):
                    reason = "Live clearance changed"
                    break
                self.drive(primitive.steer, -REVERSE_RATE, min(valid, expires))
            else:
                reason = "Reverse command limit reached"
        except TrialBlocked as error:
            if before_drive is None:
                raise
            reason = str(error)
        finally:
            self.halt()
        if reason is not None:
            record("reverse_interrupted", reason=reason)
        elapsed = time.monotonic() - start
        _, final = self.settle(require_clear=before_drive is None)
        record("reverse_stopped", commanded_s=round(elapsed, 3),
               travel_mm=round((origin - final["count"]) / COUNTS_PER_MM),
               stopped=stationary(final))
        return elapsed, reason

    def follow(self, path, *, fixed_steering: bool = False, deadline: float | None = None,
               on_progress=None, continuation=None, speed_calibration: SpeedCalibration | None = None,
               allow_unlocalized: bool = False, origin: Pose | None = None, initial_scan=None) -> str | None:
        """Follow the planned arcs until the target or a finish confirmed by on_progress."""
        samples = [self.pose if origin is None else origin]
        stations = [0.0]
        commands = [path[0].steer]
        curvatures = [curvature(path[0].steer, self.radii)]

        def append_steps(steps):
            for primitive in steps:
                base, start_mm = samples[-1], stations[-1]
                intervals = max(2, math.ceil(primitive.travel / TRACK_SAMPLE_MM))
                bend = curvature(primitive.steer, self.radii)
                for distance in np.linspace(0, primitive.travel, intervals + 1)[1:]:
                    samples.append(move(base, float(distance), primitive.steer, self.radii))
                    stations.append(start_mm + float(distance))
                    commands.append(primitive.steer)
                    curvatures.append(bend)

        append_steps(path)
        index, cycles = 0, 0
        rejoining = False
        if deadline is None:
            deadline = time.monotonic() + 32
        try:
            while time.monotonic() < deadline:
                # A rejected revolution can be replaced by the next one. The chassis still enforces the last drive deadline.
                scan_deadline = min(deadline, time.monotonic() + .24)
                result, initial_scan = initial_scan, None
                if result is None:
                    result = (self.next_scan(scan_deadline, require_clear=False, allow_unlocalized=True)
                              if allow_unlocalized else self.next_scan(scan_deadline))
                if result is None:
                    raise TrialBlocked("LiDAR sweeps timed out")
                points, state, valid = result
                if on_progress is not None and on_progress(self.pose, state):
                    return None
                if continuation is not None:
                    if more := continuation(self.pose, points):
                        self.passage, steps, terminal = more
                        append_steps(steps)
                        if terminal:
                            continuation = None
                if self.passage is not None and self.passage.reached(self.pose):
                    return "Waiting for the next verified route at the waypoint" if continuation is not None else None
                x, y = self.pose.x, self.pose.y
                index = min(range(index, min(index + 11, len(samples))),
                            key=lambda i: ((samples[i].x - x)**2 + (samples[i].y - y)**2
                                           + (80*yaw_delta(samples[i].yaw, self.pose.yaw))**2))
                closest = samples[index]
                tracking_error = math.hypot(closest.x - x, closest.y - y)
                off_path = tracking_error > TRACK_LIMIT_MM
                if tracking_error > TRACK_REJOIN_MM or (off_path and fixed_steering):
                    raise TrialBlocked("Tracking diverged from the mapped route")
                measured = float(state["measured_encoder_rate"])
                remaining = stations[-1] - stations[index] - tracking_error - TRACK_SAMPLE_MM
                allowed_curvature = math.inf
                bands = (None,)
                stopping = stopping_distance(max(FORWARD_RATE, abs(measured)))
                if speed_calibration is not None:
                    target = float(state["target_encoder_rate"])
                    try:
                        stopping, allowed_curvature = speed_calibration.current_limits(measured, target)
                    except ValueError as error:
                        raise TrialBlocked(str(error)) from error
                    if route_curvature(stations, curvatures, index, stopping) > allowed_curvature:
                        raise TrialBlocked("The current speed is too high for the upcoming turn")
                    if max(measured, target) > 1000 and not self.feasible(
                            points, stopping, self.previous_steer, margin=LIVE_CLEARANCE_MM):
                        raise TrialBlocked("Measured speed requires a clear braking arc")
                    if not math.isfinite(self.registration_error_mm):
                        raise TrialBlocked("LiDAR registration confidence is unavailable")
                    eligible = speed_calibration.eligible(
                        stations, curvatures, index, error=self.registration_error_mm,
                        tracking=tracking_error, heading=abs(yaw_delta(self.pose.yaw, closest.yaw)),
                        seconds_left=min(valid, deadline)-time.monotonic())
                    bands = tuple(band for band in eligible
                                  if (self.registration_full_support and not off_path)
                                  or band is speed_calibration.bands[0])
                a, b = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
                scheduled = commands[min(index + 2, len(commands) - 1)]
                options = []
                for band in bands:
                    request = FORWARD_RATE if band is None else band.target
                    braking = stopping if band is None else max(stopping, band.stopping)
                    checked_travel = braking
                    curve_limit = allowed_curvature if band is None else min(allowed_curvature, band.curvature)
                    if band is not None and band is not speed_calibration.bands[0]:
                        if continuation is not None and remaining <= braking:
                            continue
                        end = bisect_right(stations, stations[index] + band.preview, lo=index + 1)
                        margin = LIVE_CLEARANCE_MM + (30 if request > 1000 else 18)
                        if not live_corridor_clear(points, self.pose, samples[index:end:2], margin):
                            continue
                        checked_travel = max(braking, band.preview)
                    if request > 1000 and (curvature(self.previous_steer, self.radii) > curve_limit
                                           or not self.feasible(points, braking, self.previous_steer, margin=LIVE_CLEARANCE_MM)):
                        continue
                    lookahead = FORWARD_LOOKAHEAD_MM
                    if band is not None:
                        lookahead = max(lookahead, min(160, max(request, measured) / COUNTS_PER_MM * .34))
                    if off_path:
                        lookahead = max(lookahead, TRACK_REJOIN_LOOKAHEAD_MM)
                    aim_index = bisect_right(stations, stations[index] + lookahead, lo=index + 1) - 1
                    aim = samples[aim_index]
                    dx, dy = aim.x - x, aim.y - y
                    along, across = a * dx + b * dy, -b * dx + a * dy
                    if along <= 12:
                        raise TrialBlocked("The next mapped waypoint is behind the rear axle")
                    radius = self.radii[0] if across > 0 else self.radii[1]
                    pursuit = max(-1.0, min(1.0, -2 * radius * across / (dx*dx + dy*dy)))
                    travel = min(lookahead, math.hypot(dx, dy))
                    candidates = (scheduled,) if fixed_steering else (
                        pursuit, scheduled, self.previous_steer, -1, -.65, -.32, 0, .32, .65, 1)
                    full_sweep = max(checked_travel, travel)
                    # At low speed, the checked braking arc can extend past the waypoint while the suffix is pending.
                    for sweep in dict.fromkeys((full_sweep,) if off_path else (full_sweep, checked_travel)):
                        for candidate in dict.fromkeys(candidates):
                            if curvature(candidate, self.radii) > curve_limit:
                                continue
                            if not self.feasible(points, sweep, candidate, margin=LIVE_CLEARANCE_MM):
                                continue
                            expected = move(self.pose, min(travel, sweep), candidate, self.radii)
                            if off_path:
                                end = bisect_right(stations, stations[aim_index] + 45, lo=aim_index + 1)
                                gap = min(math.hypot(expected.x-p.x, expected.y-p.y) for p in samples[index:end])
                                if gap > min(TRACK_LIMIT_MM, tracking_error - 8):
                                    continue
                            alignment = 75 * yaw_delta(expected.yaw, aim.yaw)
                            cost = ((expected.x - aim.x) ** 2 + (expected.y - aim.y) ** 2
                                    + alignment ** 2 + 32 * (candidate - scheduled) ** 2)
                            options.append((cost, candidate))
                        if options:
                            break
                    if options:
                        break
                if not options:
                    raise TrialBlocked("Tracking diverged from the mapped route" if off_path
                                       else "Live clearance requires a new forward path")
                steering = min(options)[1]
                if speed_calibration is not None:
                    try:
                        speed_calibration.check_chassis()
                    except ValueError as error:
                        raise TrialBlocked(str(error)) from error
                valid_until = min(valid, deadline)
                if time.monotonic() >= valid_until:
                    continue
                self.drive(steering, request, valid_until)
                if self.on_event is not None:
                    heading = yaw_delta(self.pose.yaw, closest.yaw)
                    lateral = (y - closest.y) * math.cos(closest.yaw) - (x - closest.x) * math.sin(closest.yaw)
                    self.on_event("tracking", sequence=self.seq, lateral_error_mm=abs(lateral),
                                  heading_error_deg=abs(math.degrees(heading)),
                                  speed_error_cnt_s=abs(measured - state["target_encoder_rate"]))
                if off_path and not rejoining:
                    record("tracking_rejoin", error_mm=round(tracking_error, 1), target_cnt_s=request)
                rejoining = off_path
                cycles += 1
                if cycles == 1 or cycles % 5 == 0:
                    record("forward", x=round(x), y=round(y),
                           yaw=round(math.degrees(self.pose.yaw), 1), waypoint=index,
                           steering=round(steering, 2), target_cnt_s=request, measured_cnt_s=round(measured),
                           stop_mm=round(braking, 1), map_support="full" if self.registration_full_support else "partial")
        finally:
            self.halt(hold_steering=True)
        raise TrialBlocked("The forward passage reached its time limit")

    def follow_in_steps(self) -> dict:
        points, state = self.settle()
        stalled = 0
        finish_by = time.monotonic() + 56
        for _ in range(28):
            if self.passage.reached(self.pose):
                return state
            if time.monotonic() >= finish_by:
                break
            path = choose_path(self.grid, self.pose, self.passage, 0, self.radii)
            first = path[0]
            if not self.feasible(points, first.travel, first.steer):
                raise TrialBlocked("The next mapped primitive is blocked by live returns")
            start_count = state["count"]
            start_pose = self.pose
            brake_at = first.travel - 13
            step_deadline = time.monotonic() + 1.15
            try:
                while time.monotonic() < step_deadline:
                    result = self.next_scan(min(step_deadline, time.monotonic() + .15))
                    if result is None:
                        break
                    points, state, valid = result
                    progress = (state["count"] - start_count) / COUNTS_PER_MM
                    if progress >= brake_at or self.passage.reached(self.pose):
                        break
                    remaining = max(24, first.travel - progress)
                    if not self.feasible(points, remaining, first.steer):
                        break
                    self.drive(first.steer, 430, valid)
            finally:
                self.halt()
            points, state = self.settle()
            distance = (state["count"] - start_count) / COUNTS_PER_MM
            yaw = yaw_delta(self.pose.yaw, start_pose.yaw)
            if distance >= 32 and abs(first.steer) >= .65 and yaw * first.steer < -.065:
                measured_radius = abs(distance * first.steer / yaw)
                key = 0 if first.steer < 0 else 1
                low, high = ((245, 510), (155, 315))[key]
                if low <= measured_radius <= high:
                    updated = list(self.radii)
                    updated[key] = .7 * updated[key] + .3 * measured_radius
                    self.radii = tuple(updated)
            record("primitive_stopped", travel_mm=round(distance), steer=first.steer,
                   x=round(self.pose.x), y=round(self.pose.y), yaw=round(math.degrees(self.pose.yaw), 1),
                   radius_mm=[round(r) for r in self.radii])
            stalled = stalled + 1 if distance < 7 else 0
            if stalled >= 2:
                raise TrialBlocked("Repeated localized forward primitives could not move")
        raise TrialBlocked("The precision passage reached its time limit")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--no-reverse", action="store_true")
    parser.add_argument("--stepwise", action="store_true", help="Stop and replan each forward primitive")
    parser.add_argument("--radii", nargs=2, type=float, metavar=("LEFT_MM", "RIGHT_MM"), default=TURN_RADII)
    parser.add_argument("--initial-pose", nargs=3, type=float, metavar=("X_MM", "Y_MM", "YAW_DEG"),
                        help="Approximate rear-axle pose used to localize a stopped vehicle")
    ns = parser.parse_args()
    with np.load(ns.map, allow_pickle=False) as data:
        grid = Map(data["free"], data["occupied"], tuple(data["bounds"]))
        x, y = data["marker"]
        passage = Passage(float(x), float(y), float(data["axis"]), int(data["side"]))
    if not all(math.isfinite(r) and 150 <= r <= 650 for r in ns.radii):
        raise TrialBlocked("Turn radii must be finite and between 150 and 650 mm")
    runner = FieldRun(grid, passage, tuple(ns.radii))
    if not stationary(runner.initial):
        raise TrialBlocked("The chassis must be parked")
    if ns.initial_pose is not None:
        x, y, yaw = ns.initial_pose
        runner.pose = Pose(x, y, math.radians(yaw))
    runner.count = runner.initial["count"]
    _, state = runner.settle(initial=True)
    path = choose_path(grid, runner.pose, passage, 0 if ns.no_reverse else REVERSE_DISTANCE_MM, runner.radii)
    if path[0].travel < 0:
        verify_reverse_exit(grid, runner.pose, passage, path[0], runner.radii)
    record("route_ready", segments=len(path), reverse_mm=round(max(0, -path[0].travel)),
           forward_mm=round(sum(max(0, p.travel) for p in path)))
    if not ns.execute:
        return 0
    try:
        runner.lock()
        actual = runner.state()
        if actual["count"] != state["count"] or not stationary(actual):
            raise TrialBlocked("The vehicle moved before taking the lease")
        if path[0].travel < 0:
            runner.reverse(path[0])
            path = choose_path(grid, runner.pose, passage, 0, runner.radii)
            record("route_after_reverse", segments=len(path),
                   forward_mm=round(sum(p.travel for p in path)))
        if ns.stepwise:
            final = runner.follow_in_steps()
            record("pillar_passed", stopped=stationary(final), final_count=final["count"])
            return 0
        for attempt in range(3):
            try:
                runner.follow(path)
                _, final = runner.settle()
                if not passage.reached(runner.pose):
                    raise TrialBlocked("The stopped pose does not confirm a complete passage")
                record("pillar_passed", stopped=stationary(final), final_count=final["count"])
                return 0
            except TrialBlocked as error:
                record("replan", reason=str(error), attempt=attempt + 1)
                if attempt == 2:
                    raise
                runner.settle()
                path = choose_path(grid, runner.pose, passage, 0, runner.radii)
    finally:
        runner.release()
        end = time.monotonic() + 1.6
        while not stationary(final := runner.state()) and time.monotonic() < end:
            time.sleep(.05)
        record("final_state", stopped=stationary(final), final_count=final["count"])
    return 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, TrialBlocked) as error:
        record("blocked", reason=str(error))
        raise SystemExit(1)
