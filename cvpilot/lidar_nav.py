#!/usr/bin/env python3
"""Drive successive laps using the forward LiDAR, and record the same scans for mapping."""

from __future__ import annotations

import argparse
from collections import deque
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np

from course_benchmark import BENCHMARK_DIRECTORY, MODES, CourseBenchmark, read_events
from course_map import (AXLE_TO_LIDAR, BODY_MM, CELL_MM, REVERSE_RADII, LapLine, Map, Pose, Registration, arc_offsets,
                        assemble, move, scan_points, yaw_delta)
from course_speed import (COUNTS_PER_MM, DEFAULT_CALIBRATION, FORWARD_COAST_MM, SpeedCalibration, curvature,
                          route_curvature, stopping_distance)
from course_trial import OUTER_OFFSET_MM, SCAN_DEADLINE_S, TrialBlocked, fetch_scan, front_wall, outer_lane, stationary
from mapped_course import FORWARD_RATE, LIVE_CLEARANCE_MM, FieldRun, live_arc_clear, record


DEFAULT_MAP = BENCHMARK_DIRECTORY.parent / "map.npz"
START_RADIUS_MM = 150
PREVIEW_MM = 180
TURN_BLEND_MM = 110
LOCAL_STEERS = (0, -.32, .32, -.65, .65, -1, 1)
REJOIN_REVERSE_RATE = 650
REJOIN_REVERSE_SWEEP_MM = 140
REJOIN_REVERSE_COMMAND_S = .50
REJOIN_REVERSE_HISTORY_NS = 2_250_000_000


class NoForwardArc(TrialBlocked):
    pass


def turn_entry_mm(direction: int, radii: tuple[float, float]) -> float:
    return radii[0 if direction > 0 else 1] + OUTER_OFFSET_MM - AXLE_TO_LIDAR


def start_on_straight(scan: dict, direction: int, radii: tuple[float, float]) -> bool:
    course = scan["course"]
    outer = course.get("right" if direction > 0 else "left")
    ahead = front_wall(course["segments"], max_slope=1.15)
    return (outer is not None and abs(outer["heading_deg"]) <= 10
            and (ahead is None or ahead >= turn_entry_mm(direction, radii) + TURN_BLEND_MM + START_RADIUS_MM))


def wall_steer(scan: dict, direction: int, radii: tuple[float, float]) -> float:
    course = scan["course"]
    outer = "right" if direction > 0 else "left"
    lane = outer_lane(course, outer)
    ahead = front_wall(course["segments"], max_slope=1.15)
    if ahead is None:
        return lane
    entry = turn_entry_mm(direction, radii)
    turning = max(0., min(1., (entry + TURN_BLEND_MM - ahead) / TURN_BLEND_MM))
    return (1 - turning) * lane - direction * turning


class CourseEvidence:
    def __init__(self, evidence=None, origin=(-4000, -1600)):
        self.values = np.zeros((281, 401), np.int8) if evidence is None else np.asarray(evidence, np.int8)
        self.origin = tuple(int(value) for value in origin)

    def observe(self, pose: Pose, scans: list[np.ndarray]) -> None:
        cells, sums = [], []
        for cloud in scans:
            # scan_points has already limited the cloud to the calibrated front sector.
            r = np.linalg.norm(cloud, axis=1)
            cloud = cloud[(r > 0) & (r <= 3600)]
            cells.append(np.floor(cloud / 16).astype(int))
            sums.append(cloud)
        cloud = np.vstack(sums)
        if len(cloud) < 100:
            raise TrialBlocked("Insufficient returns to update the course map")
        cells = np.vstack(cells)
        _, inverse, hits = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
        center = np.column_stack((np.bincount(inverse, cloud[:, 0]), np.bincount(inverse, cloud[:, 1]))) / hits[:, None]
        points = center[hits >= (2 if len(scans) > 1 else 1)]
        free, occupied = assemble([(*pose.lidar(), points)], self.origin, self.values.shape)
        moving_inside = (free != 0) & (occupied == 0)
        seen = occupied != 0
        self.values[moving_inside] = np.maximum(-12, self.values[moving_inside] - 2)
        self.values[seen] = np.minimum(12, self.values[seen] + 5)
        rear, nose, side = BODY_MM
        corners = np.array([pose.project(x, y) for x, y in
                            ((rear-16, -side-16), (nose+16, -side-16), (nose+16, side+16), (rear-16, side+16))])
        footprint = np.zeros_like(free)
        cv2.fillConvexPoly(footprint, np.rint((corners-self.origin)/CELL_MM).astype(np.int32), 1)
        blind = (footprint != 0) & (self.values == 0)
        self.values[blind] = -2

    def grid(self, *, margin: float = 17) -> Map:
        ys, xs = np.nonzero(self.values)
        if not len(xs):
            raise TrialBlocked("No mapped coverage")
        a, b = max(0, int(xs.min()) - 17), min(self.values.shape[1], int(xs.max()) + 18)
        c, d = max(0, int(ys.min()) - 17), min(self.values.shape[0], int(ys.max()) + 18)
        evidence = self.values[c:d, a:b]
        return Map(evidence < 0, evidence > 0,
                   (self.origin[0]+a*CELL_MM, self.origin[1]+c*CELL_MM), margin=margin)

    def save(self, path: Path, laps: Laps, pose: Pose, status: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".npz.tmp")
        with temporary.open("wb") as stream:
            np.savez_compressed(stream, evidence=self.values, origin=self.origin, resolution_mm=CELL_MM,
                               initial=(laps.home.x, laps.home.y, laps.home.yaw), pose=(pose.x, pose.y, pose.yaw),
                               direction=laps.direction, trace=laps.trace, lap_times_ms=laps.times, status=status)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)


class Slam:
    def __init__(self, evidence: CourseEvidence, pose: Pose):
        self.evidence, self.last_fused = evidence, pose
        self.grid = evidence.grid()
        self.registration = Registration(self.grid)

    def fuse(self, pose: Pose, points: np.ndarray) -> bool:
        if not changed_view(self.last_fused, pose):
            return False
        self.evidence.observe(pose, [points])
        self.grid = self.evidence.grid()
        self.registration = Registration(self.grid)
        self.last_fused = pose
        return True


def changed_view(previous: Pose, pose: Pose) -> bool:
    return (math.hypot(pose.x - previous.x, pose.y - previous.y) >= 120
            or abs(yaw_delta(pose.yaw, previous.yaw)) >= math.radians(15))


class Laps:
    def __init__(self, home: Pose, direction: int, target: int):
        self.home, self.direction, self.target = home, direction, target
        self.previous = home
        self.turned = 0.0
        self.times: list[float] = []
        self.recoveries = 0
        self.trace = [[home.x, home.y, home.yaw]]

    def along(self, pose: Pose) -> float:
        return (math.cos(self.home.yaw) * (pose.x - self.home.x)
                + math.sin(self.home.yaw) * (pose.y - self.home.y))

    def at_home(self, pose: Pose) -> bool:
        return (math.hypot(pose.x - self.home.x, pose.y - self.home.y) <= START_RADIUS_MM
                and abs(yaw_delta(pose.yaw, self.home.yaw)) <= math.radians(25))

    def observe(self, pose: Pose) -> float | None:
        previous, self.previous = self.previous, pose
        self.turned += self.direction * yaw_delta(pose.yaw, previous.yaw)
        if math.hypot(pose.x - self.trace[-1][0], pose.y - self.trace[-1][1]) >= 8:
            self.trace.append([pose.x, pose.y, pose.yaw])
        before, after = self.along(previous), self.along(pose)
        if self.turned >= math.tau - math.radians(40) and before < 0 <= after and self.at_home(pose):
            return -before / (after - before)
        return None


class Preview:
    def __init__(self, slam: Slam, laps: Laps, mode: str):
        self.slam, self.laps = slam, laps
        self.started = time.monotonic()
        self.last = -math.inf
        self.speed = []
        self.benchmark = {"mode": mode}
        self.grid = {}
        self.update_grid()

    def update_grid(self) -> None:
        grid = self.slam.grid
        cells = np.where(grid.occupied, 1, np.where(grid.free, -1, 0)).ravel()
        boundaries = np.r_[0, np.flatnonzero(cells[1:] != cells[:-1]) + 1, len(cells)]
        self.grid = {"origin": grid.origin, "mm": CELL_MM, "width": grid.w, "height": grid.h,
                     "runs": np.column_stack((cells[boundaries[:-1]], np.diff(boundaries))).ravel().tolist()}

    def publish(self, pose: Pose, state: dict, status: str, *, steer: float = 0,
                travel: float = 0, radii=(), reason: str | None = None) -> None:
        now = time.monotonic()
        elapsed = round((now - self.started) * 1000)
        if status == "running" and now - self.last < .25:
            return
        self.last = now
        self.speed.append([elapsed, state["target_encoder_rate"], state["measured_encoder_rate"]])
        planned = [move(pose, distance, steer, radii) for distance in np.linspace(0, travel, 12)] if travel else []
        home = self.laps.home
        data = {"status": status, "updated_ms": time.time_ns() // 1_000_000, "grid": self.grid,
                "pose": [pose.x, pose.y, pose.yaw], "start": [home.x, home.y],
                "trace": [sample[:2] for sample in self.laps.trace],
                "planned": [[point.x, point.y] for point in planned],
                "laps": len(self.laps.times), "target_laps": self.laps.target,
                "run": {"elapsed_ms": elapsed, "lap_ms": self.laps.times[-1] if self.laps.times else None,
                        "benchmark": self.benchmark,
                        "speed": self.speed, "peak_cnt_s": max(abs(p[2]) for p in self.speed),
                        "stops": {"planned": self.laps.recoveries, "protection": int(status == "blocked")},
                        "last_stop": {"kind": "blocked", "reason": reason, "elapsed_ms": elapsed} if reason else None}}
        paths = (Path("/run/pi-tractor-lidar-map.json"), BENCHMARK_DIRECTORY.parent / "latest-map.json")
        for path in paths if status != "running" else paths[:1]:
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(".tmp")
            temporary.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
            os.replace(temporary, path)


def acquire():
    scans = {}
    deadline = time.monotonic() + 6
    while len(scans) < 10 and time.monotonic() < deadline:
        scan, _ = fetch_scan()
        if scan:
            if scan["course"].get("fov_deg") != 180:
                raise TrialBlocked("LiDAR navigation requires the calibrated front 180-degree scan")
            scans[scan["sequence"]] = scan
        time.sleep(.018)
    if len(scans) < 10:
        raise TrialBlocked("Could not acquire ten complete LiDAR sweeps")
    return list(scans.values())


def load_slam(path: Path | None, scans: list[dict]) -> tuple[Slam, Pose]:
    if path is not None and path.is_file():
        with np.load(path, allow_pickle=False) as saved:
            if int(saved["resolution_mm"]) != CELL_MM:
                raise TrialBlocked("The saved map has a different resolution")
            seed = Pose(*map(float, saved["pose"]))
            evidence = CourseEvidence(saved["evidence"], saved["origin"])
    else:
        seed = Pose(-AXLE_TO_LIDAR, 0, 0)
        evidence = CourseEvidence()
        evidence.observe(seed, [scan_points(scan) for scan in scans])
    return Slam(evidence, seed), seed


class LiveForwardSpace:
    origin = np.array((-400, -600))
    shape = (61, 71)
    rear, nose, half_width = BODY_MM
    margin = LIVE_CLEARANCE_MM
    corners = ((rear-margin, -half_width-margin), (nose+margin, -half_width-margin),
               (nose+margin, half_width+margin), (rear-margin, half_width+margin))
    center = Pose(0, 0, 0)

    def __init__(self, points: np.ndarray, recent=(), *, observed_only=False):
        self.points = points
        free, occupied = assemble([(0, 0, 0, points)], self.origin, self.shape)
        if recent:
            views = [(*pose.project(AXLE_TO_LIDAR, 0), pose.yaw, cloud) for pose, cloud in recent]
            old_free, old_occupied = assemble([(x - AXLE_TO_LIDAR, y, yaw, cloud) for x, y, yaw, cloud in views],
                                             self.origin, self.shape)
            occupied |= old_occupied & (free == 0)
            free |= old_free
            if not observed_only:
                for pose, _ in recent:
                    cv2.fillConvexPoly(free, self.polygon(pose), 1)
        current_body = np.zeros(self.shape, np.uint8)
        cv2.fillConvexPoly(current_body, self.polygon(self.center), 1)
        self.blocked = ((free == 0) | (occupied != 0)) & (current_body == 0)

    def polygon(self, offset):
        corners = np.array([offset.project(x, y) for x, y in self.corners]) - (AXLE_TO_LIDAR, 0)
        return np.rint((corners - self.origin) / CELL_MM).astype(np.int32)

    def clear(self, length, steer, radii, *, start=None):
        swept = np.zeros(self.shape, np.uint8)
        for offset in arc_offsets(length, steer, radii):
            if start is not None:
                offset = Pose(*start.project(offset.x, offset.y), start.yaw + offset.yaw)
            polygon = self.polygon(offset)
            if (polygon < 0).any() or (polygon >= self.shape[::-1]).any():
                return False
            cv2.fillConvexPoly(swept, polygon, 1)
        points = self.points
        if start is not None:
            x, y = start.project(AXLE_TO_LIDAR, 0)
            c, s = math.cos(start.yaw), math.sin(start.yaw)
            points = (points - (x - AXLE_TO_LIDAR, y)) @ ((c, -s), (s, c))
        return (not (self.blocked & (swept != 0)).any()
                and live_arc_clear(points, length, steer, radii, margin=self.margin))


def relative_views(reference, rows, since, before):
    x, y, angle = reference.x, reference.y, reference.yaw
    c, s = math.cos(angle), math.sin(angle)
    return [(Pose(c*(p.x-x)+s*(p.y-y), -s*(p.x-x)+c*(p.y-y), yaw_delta(p.yaw, angle)), cloud)
            for stamp, p, cloud in rows if since <= stamp < before]


def rejoin_steer(space, desired, travel, radii, *, max_curvature=math.inf):
    choices = sorted(dict.fromkeys((desired, *LOCAL_STEERS)), key=lambda steer: abs(steer - desired))
    return next((steer for steer in choices
                 if curvature(steer, radii) <= max_curvature and space.clear(travel, steer, radii)), None)


def plan_rejoin(points, recent, desired, travel, radii, *, max_curvature=math.inf):
    space = LiveForwardSpace(points, recent, observed_only=True)
    steer = rejoin_steer(space, desired, travel, radii, max_curvature=max_curvature)
    if steer is not None:
        return steer, False
    if space.clear(-REJOIN_REVERSE_SWEEP_MM, 0, REVERSE_RADII):
        return desired, True
    return None


def recovery_stamp(runner):
    stamp = runner.scan.get("scan_monotonic_ns")
    if not stamp:
        raise TrialBlocked("The recovery sweep has no decode timestamp")
    return stamp


def recover_lane(runner, history, direction, travel, deadline, emit, *, max_curvature=math.inf):
    runner.halt(hold_steering=True)
    points, state = runner.settle(require_clear=False)
    if runner.registration_error_mm > 25:
        raise TrialBlocked("The parked pose cannot verify a recovery route")
    expires = min(deadline, time.monotonic() + REJOIN_REVERSE_COMMAND_S)
    since = round(expires * 1_000_000_000) - REJOIN_REVERSE_HISTORY_NS
    stamp = recovery_stamp(runner)
    recent = relative_views(runner.pose, history, since, stamp)
    desired = wall_steer(runner.scan, direction, runner.radii)
    plan = plan_rejoin(points, recent, desired, travel, runner.radii, max_curvature=max_curvature)
    if plan is None:
        raise TrialBlocked("Recent LiDAR coverage does not verify a recovery route")
    steer, reverse = plan
    valid = stamp / 1_000_000_000 + SCAN_DEADLINE_S
    if not reverse:
        return steer, points, state, valid

    origin = state["count"]
    started = time.monotonic()
    expires = min(deadline, started + REJOIN_REVERSE_COMMAND_S)
    since = round(expires * 1_000_000_000) - REJOIN_REVERSE_HISTORY_NS
    commanded = False
    emit("reverse_plan", sweep_mm=REJOIN_REVERSE_SWEEP_MM, max_command_s=REJOIN_REVERSE_COMMAND_S)
    try:
        while time.monotonic() < min(expires, valid):
            backed = (origin - state["count"]) / COUNTS_PER_MM
            measured = state["measured_encoder_rate"]
            if backed < -3 or not math.isfinite(measured) or measured > 50:
                raise TrialBlocked("The encoder did not follow the recovery direction")
            remaining = REJOIN_REVERSE_SWEEP_MM - backed
            recent = relative_views(runner.pose, history, since, recovery_stamp(runner))
            if (remaining <= 0 or runner.registration_error_mm > 25 or
                    not LiveForwardSpace(points, recent, observed_only=True).clear(-remaining, 0, REVERSE_RADII)):
                raise TrialBlocked("LiDAR could not verify the remaining reverse sweep")
            if time.monotonic() >= min(expires, valid):
                break
            runner.drive(0, -REJOIN_REVERSE_RATE, min(expires, valid))
            commanded = True
            result = runner.next_scan(expires, require_clear=False)
            if result is None:
                break
            points, state, valid = result
    finally:
        zero_requested = time.monotonic()
        runner.halt()
    if not commanded:
        raise TrialBlocked("The reverse plan expired before driving")
    while time.monotonic() < started + 1:
        state = runner.state()
        stopped_at = time.monotonic()
        if stationary(state) and stopped_at <= started + 1:
            break
        time.sleep(.01)
    else:
        raise TrialBlocked("The reverse did not stop within one second")

    points, state = runner.settle(require_clear=False)
    backed = (origin - state["count"]) / COUNTS_PER_MM
    emit("reverse_stopped", travel_mm=round(backed, 1), command_s=round(min(expires, zero_requested) - started, 3),
         stopped_s=round(stopped_at - started, 3))
    if not 0 <= backed <= REJOIN_REVERSE_SWEEP_MM or runner.registration_error_mm > 25:
        raise TrialBlocked("The reverse stopped outside the verified sweep")
    stamp = recovery_stamp(runner)
    recent = relative_views(runner.pose, history, stamp - REJOIN_REVERSE_HISTORY_NS, stamp)
    steer = rejoin_steer(LiveForwardSpace(points, recent, observed_only=True), steer, travel, runner.radii,
                         max_curvature=max_curvature)
    if steer is None:
        raise TrialBlocked("The new LiDAR sweep does not verify the forward exit")
    return steer, points, state, stamp / 1_000_000_000 + SCAN_DEADLINE_S


def local_drive(runner: FieldRun, points, desired: float, state: dict, valid_until: float,
                calibration: SpeedCalibration | None, *, slow: bool = False,
                forward_rate: int = FORWARD_RATE, recent=(), lateral_error_mm=math.inf,
                heading_error=math.inf, speed_ceiling=math.inf) -> tuple[float, int, float]:
    measured, target = state["measured_encoder_rate"], state["target_encoder_rate"]
    coast = FORWARD_COAST_MM if forward_rate <= FORWARD_RATE else 55
    braking = stopping_distance(max(forward_rate, abs(measured), abs(target)), coast=coast)
    curvature_limit = math.inf
    live_space = None

    def clear(travel, steer):
        nonlocal live_space
        if runner.feasible(points, travel, steer, margin=LIVE_CLEARANCE_MM):
            return True
        if live_space is None:
            live_space = LiveForwardSpace(points, recent)
        return live_space.clear(travel, steer, runner.radii)

    if calibration is not None:
        braking, curvature_limit = calibration.current_limits(measured, target)
        if abs(measured) > 1000 and not clear(braking, runner.previous_steer):
            raise NoForwardArc("The current speed has no verified braking arc")
    requested_bend = curvature(desired, runner.radii)
    bounded = desired
    has_high_band = calibration is not None and calibration.bands[-1].target > 1000
    if has_high_band and requested_bend > curvature_limit:
        radius = runner.radii[0 if desired < 0 else 1]
        bounded = math.copysign(math.nextafter(curvature_limit * radius, 0), desired)
    choices = sorted(dict.fromkeys((desired, bounded, *LOCAL_STEERS)),
                     key=lambda steer: abs(steer - desired))
    arcs = ((steer, travel) for travel in dict.fromkeys((max(braking, PREVIEW_MM), braking)) for steer in choices)
    for steer, travel in arcs:
        bend = curvature(steer, runner.radii)
        if bend > curvature_limit or not clear(travel, steer):
            continue
        rate = forward_rate
        if calibration is not None:
            horizon = max(travel, calibration.bands[-1].preview)
            candidates = calibration.eligible([0, horizon], [bend, bend], 0, error=runner.registration_error_mm,
                                              tracking=lateral_error_mm, heading=heading_error,
                                              seconds_left=valid_until-time.monotonic())
            for band in candidates:
                if band.target > 1000 and requested_bend > band.curvature:
                    continue
                first_band = band is calibration.bands[0]
                preview = max(travel, band.stopping if first_band else band.preview)
                medium_pose = 1000 < band.target <= 1500 and runner.registration_valid
                trusted = runner.registration_full_support or medium_pose or (has_high_band and band.target <= 1000)
                if band.target <= speed_ceiling and (first_band or (trusted and not slow)) and clear(preview, steer):
                    rate, travel = band.target, preview
                    break
            else:
                continue
        return steer, rate, travel
    raise NoForwardArc("No forward arc with verified braking clearance")


def line_command(line: LapLine, runner: FieldRun, calibration: SpeedCalibration):
    desired, lateral, heading, station = line.track(runner.pose, runner.radii)
    if lateral > 105:
        raise TrialBlocked("The chassis left the verified lap line")
    bands = calibration.bands
    ceiling = next((band.target for band in reversed(bands[1:])
                    if route_curvature(line.preview_stations, line.preview_curvatures, station, band.preview)
                    <= band.curvature), bands[0].target)
    return desired, lateral, math.degrees(heading), ceiling


def drive_laps(args, benchmark: CourseBenchmark) -> int:
    from a733_chassis_ws import DEFAULT_CONFIG, daemon_request, reply_json

    initial = json.loads(reply_json(daemon_request("state")))
    if not stationary(initial):
        raise TrialBlocked("The chassis must start stationary")
    scans = acquire()
    for scan in scans:
        benchmark.emit("bootstrap_scan", frame=scan)
    slam, seed = load_slam(args.map, scans)
    runner = FieldRun(slam.grid, None, on_event=benchmark.emit)
    runner.registration = slam.registration
    runner.pose, runner.count = seed, initial["count"]
    points, state = runner.settle(initial=True, require_clear=False)
    if state["count"] != initial["count"] or not stationary(state):
        raise TrialBlocked("The chassis moved during LiDAR startup")
    start_pose = runner.pose
    line = None
    if args.line is not None:
        if not args.map.is_file():
            raise TrialBlocked("A fitted lap line requires its saved map")
        data = args.line.read_bytes()
        stored_line = benchmark.directory / "line.npz"
        stored_line.write_bytes(data)
        benchmark.metadata["line_sha256"] = sha256(data).hexdigest()
        line = LapLine(stored_line)
        benchmark.metadata["line_nominal_peak_steer"] = peak_steer = line.peak_steering(runner.radii)
        if peak_steer > 1.001:
            raise TrialBlocked("The lap line curvature exceeds the chassis steering range")
        grid = slam.grid
        if not line.clears(Map(grid.free, grid.occupied, grid.origin, margin=35)):
            raise TrialBlocked("The fitted lap line does not clear the current map")
    home = start_pose if line is None else line.start
    laps = Laps(home, 1 if args.direction == "ccw" else -1, args.laps)
    laps.previous = start_pose
    laps.trace[0] = [start_pose.x, start_pose.y, start_pose.yaw]
    if line is not None and (line.direction != laps.direction or not laps.at_home(start_pose)):
        raise TrialBlocked("The chassis must face the fitted line from its straight start")
    if not start_on_straight(runner.scan, laps.direction, runner.radii):
        raise TrialBlocked("The start and finish need a straight section")
    start_registration = None
    if line is None:
        start_evidence = CourseEvidence()
        start_evidence.observe(start_pose, [scan_points(scan) for scan in scans])
        start_registration = Registration(start_evidence.grid())
    benchmark.metadata.update(start_pose=laps.trace[0], target_laps=args.laps, direction=args.direction,
                              target_rate_cnt_s=args.speed,
                              chassis_sha256=sha256(DEFAULT_CONFIG.read_bytes()).hexdigest())
    calibration = None
    source = args.speed_calibration or (DEFAULT_CALIBRATION if line is None else args.line.with_suffix(".json"))
    if args.benchmark == "rolling" and (args.speed_calibration or line is not None or source.is_file()):
        stored = benchmark.directory / "speed-calibration.json"
        data = source.read_bytes()
        stored.write_bytes(data)
        benchmark.metadata["speed_calibration_sha256"] = sha256(data).hexdigest()
        calibration = SpeedCalibration.load(stored, DEFAULT_CONFIG, runner.max_rate, mapped_line=line is not None)
    if line is None:
        desired = wall_steer(runner.scan, laps.direction, runner.radii)
        local_drive(runner, points, desired, state, time.monotonic() + .13, calibration, forward_rate=args.speed)
    else:
        desired, lateral, heading, ceiling = line_command(line, runner, calibration)
        benchmark.metadata["target_rate_cnt_s"] = calibration.bands[-1].target
        local_drive(runner, points, desired, state, time.monotonic() + .13, calibration, forward_rate=args.speed,
                    lateral_error_mm=lateral, heading_error=math.radians(heading), speed_ceiling=ceiling)
    if not args.execute:
        benchmark.finish("verified_departure", parked=True, laps=0)
        return 0

    preview = Preview(slam, laps, args.benchmark)
    preview.benchmark["run_id"] = benchmark.directory.name
    status, reason = "blocked", "The lap time limit expired"
    runner.lock()
    previous_ns = runner.scan.get("scan_monotonic_ns") or time.monotonic_ns()
    last_crossing = None
    parked = False
    views = []
    last_view = start_pose
    recent_scans = deque(maxlen=5)
    path_scans = deque(maxlen=24)
    recovery_used = False
    relative_pose = Pose(0, 0, 0)
    last_count = initial["count"]
    try:
        current = runner.state()
        if not stationary(current) or current["count"] != initial["count"]:
            raise TrialBlocked("The chassis moved after the departure check")
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            result = runner.next_scan(min(deadline, time.monotonic() + .24), require_clear=False,
                                      allow_unlocalized=line is None)
            if result is None:
                raise TrialBlocked("Fresh LiDAR sweeps timed out")
            points, state, valid = result
            pose = runner.pose
            relative_pose = move(relative_pose, (state["count"] - last_count) / COUNTS_PER_MM,
                                 runner.previous_steer, runner.radii)
            last_count = state["count"]
            stamp = runner.scan.get("scan_monotonic_ns") or time.monotonic_ns()
            if last_crossing is not None and stationary(state):
                raise TrialBlocked("The chassis stopped before the last lap")
            crossing = laps.observe(pose)
            if crossing is not None and last_crossing is not None and previous_ns < stamp:
                match = (pose, runner.registration_error_mm) if start_registration is None else start_registration.locate(points, pose)
                if match is not None and laps.at_home(match[0]):
                    crossing_ns = previous_ns + round(crossing * (stamp - previous_ns))
                    duration = round((crossing_ns - last_crossing) / 1e6, 3)
                    laps.times.append(duration)
                    laps.turned -= math.tau
                    last_crossing = crossing_ns
                    recovery_used = False
                    benchmark.emit("lap", lap=len(laps.times), lap_ms=duration, crossing_monotonic_ns=crossing_ns)
                    if len(laps.times) == laps.target:
                        status, reason = "lap_completed", None
                        break
            previous_ns = stamp
            if line is None:
                desired = wall_steer(runner.scan, laps.direction, runner.radii)
                slow = abs(desired) > .65
                speed_ceiling = math.inf
                course = runner.scan["course"]
                outer_wall = course.get("right" if laps.direction > 0 else "left")
                lateral = abs(outer_wall["mm"] - OUTER_OFFSET_MM) if outer_wall else None
                heading = abs(outer_wall["heading_deg"]) if outer_wall else None
            else:
                desired, lateral, heading, speed_ceiling = line_command(line, runner, calibration)
                slow = False
            benchmark.emit("tracking", lateral_error_mm=lateral, heading_error_deg=heading,
                           speed_error_cnt_s=abs(state["measured_encoder_rate"] - state["target_encoder_rate"]))
            if calibration is not None:
                calibration.check_chassis()
                if line is None:
                    ahead = front_wall(course["segments"], max_slope=1.15)
                    if ahead is not None:
                        slow |= ahead < turn_entry_mm(laps.direction, runner.radii) + TURN_BLEND_MM + calibration.bands[-1].preview
                    if slow and calibration.bands[-1].target > 1000:
                        speed_ceiling, slow = 1000, False
                    stop_approach = math.hypot(pose.x - home.x, pose.y - home.y) < calibration.bands[-1].preview + 150
                    slow |= len(laps.times) == laps.target - 1 and laps.turned > 5 and stop_approach
            started = time.monotonic_ns()
            recent = relative_views(relative_pose, recent_scans, stamp - 1_200_000_000, stamp)
            if not recent_scans or stamp - recent_scans[-1][0] >= 185_000_000:
                recent_scans.append((stamp, relative_pose, points))
            if (line is None and args.benchmark == "rolling" and runner.scan.get("scan_monotonic_ns") and runner.registration_valid
                    and runner.registration_error_mm <= 25):
                path_scans.append((stamp, pose, points))
            source = "rolling"
            try:
                steer, rate, travel = local_drive(runner, points, desired, state, valid, calibration, slow=slow,
                                                 forward_rate=args.speed, recent=recent,
                                                 lateral_error_mm=math.inf if lateral is None else lateral,
                                                 heading_error=math.inf if heading is None else math.radians(heading),
                                                 speed_ceiling=speed_ceiling)
            except NoForwardArc:
                if line is not None or args.benchmark != "rolling" or recovery_used or last_crossing is None:
                    raise
                recovery_used = True
                travel = PREVIEW_MM
                rate = min(args.speed, FORWARD_RATE)
                max_curvature = math.inf
                if calibration is not None:
                    band = calibration.bands[0]
                    rate, travel, max_curvature = band.target, max(travel, band.stopping), band.curvature
                steer, points, state, valid = recover_lane(runner, path_scans, laps.direction, travel, deadline,
                                                          benchmark.emit, max_curvature=max_curvature)
                if calibration is not None:
                    calibration.check_chassis()
                laps.recoveries += 1
                pose = runner.pose
                laps.observe(pose)
                previous_ns = runner.scan["scan_monotonic_ns"]
                relative_pose, last_count = Pose(0, 0, 0), state["count"]
                recent_scans.clear()
                path_scans.clear()
                source = "recovery"
            benchmark.emit("planning_result", source=source, submitted_ns=started, desired_steer=desired,
                           steer=steer, target_cnt_s=rate, travel_mm=travel)
            if time.monotonic() >= min(valid, deadline):
                if source == "recovery":
                    raise TrialBlocked("The forward rejoin sweep expired before driving")
                continue
            runner.drive(steer, rate, min(valid, deadline))
            if last_crossing is None:
                last_crossing = runner.control.command_sent_ns or time.monotonic_ns()
            if runner.registration_valid and changed_view(last_view, pose):
                views.append((pose, points))
                last_view = pose
            preview.publish(pose, state, "running", steer=steer, travel=travel, radii=runner.radii)
    except (TrialBlocked, OSError, ValueError) as error:
        status, reason = "blocked", str(error)
    except KeyboardInterrupt:
        status, reason = "interrupted", "Stopped by the local operator"
    finally:
        try:
            runner.halt(hold_steering=True)
            _, state = runner.settle(require_clear=False)
            parked = stationary(state)
        except (TrialBlocked, OSError, ValueError) as error:
            status, reason = "blocked", str(error)
        finally:
            runner.release()
    if status == "lap_completed" and (not parked or not laps.at_home(runner.pose) or
                                     (line is not None and not start_on_straight(runner.scan, laps.direction, runner.radii))):
        status, reason = "blocked", "The chassis did not stop in the start area"
    if status == "lap_completed":
        benchmark.emit("finish_confirmation", count=state["count"],
                       distance_mm=math.hypot(runner.pose.x - home.x, runner.pose.y - home.y))
    for pose, points in views:
        slam.evidence.observe(pose, [points])
    if views:
        slam.grid = slam.evidence.grid()
        preview.update_grid()
    slam.evidence.save(benchmark.map, laps, runner.pose, status)
    if parked:
        slam.evidence.save(args.map, laps, runner.pose, status)
    report = benchmark.finish(status, parked=parked, laps=len(laps.times), reason=reason,
                              stops={"planned": laps.recoveries, "protection": int(status == "blocked")})
    preview.benchmark.update(metrics=report["metrics"], recording_complete=report["recording_complete"],
                             lap_times_ms=laps.times, parked=parked,
                             first_command_to_finish_confirmation_ms=report["first_command_to_finish_confirmation_ms"])
    preview.publish(runner.pose, state, status, reason=reason)
    record("result", status=status, parked=parked, laps=len(laps.times), reason=reason,
           recording_complete=report["recording_complete"])
    return 0 if status == "lap_completed" and report["recording_complete"] else 1


def replay(path: Path, output: Path | None = None) -> int:
    frames = (row["frame"] for row in read_events(path) if row["event"] in ("bootstrap_scan", "scan"))
    scans = []
    for _ in range(10):
        scan = next(frames, None)
        if scan is None:
            raise TrialBlocked("The recording has fewer than ten bootstrap sweeps")
        scans.append(scan)
    slam, pose = load_slam(None, scans)
    trajectory = Laps(pose, 1, 3)
    matched, rejected = 0, 0
    for scan in frames:
        points = scan_points(scan)
        match = slam.registration.locate(points, pose)
        if match is None:
            rejected += 1
            continue
        pose, _ = match
        trajectory.observe(pose)
        slam.fuse(pose, points)
        matched += 1
    if matched and output is not None:
        slam.evidence.save(output, trajectory, pose, "replayed")
    record("replay", matched=matched, rejected=rejected, pose=[pose.x, pose.y, pose.yaw])
    return 0 if matched else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--direction", choices=("ccw", "cw"), default="ccw")
    parser.add_argument("--laps", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=300)
    parser.add_argument("--speed", type=int, default=FORWARD_RATE, metavar="CNT/S",
                        help="Encoder target for a fixed-speed run (up to 1000)")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--benchmark", choices=MODES, default="fixed")
    parser.add_argument("--benchmark-directory", type=Path, default=BENCHMARK_DIRECTORY)
    parser.add_argument("--speed-calibration", type=Path)
    parser.add_argument("--line", type=Path, help="Use a fitted lap line and its adjacent speed calibration")
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path, help="Save the replayed map")
    args = parser.parse_args()
    if args.replay is not None:
        return replay(args.replay, args.output)
    if args.laps < 1 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("A run needs a positive lap count and time limit")
    if not 0 < args.speed <= 1000:
        parser.error("A fixed encoder target must be between 1 and 1000 cnt/s")
    if args.line is not None and args.benchmark != "rolling":
        parser.error("--line requires --benchmark rolling")
    import fcntl

    with Path("/run/pi-tractor-lidar-navigation.lock").open("w", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise TrialBlocked("Another LiDAR run holds the navigation lock") from error
        benchmark = CourseBenchmark(args.benchmark_directory, args.map, args.benchmark, execute=args.execute)
        record("benchmark", directory=str(benchmark.directory))
        try:
            return drive_laps(args, benchmark)
        except (TrialBlocked, OSError, ValueError, KeyboardInterrupt) as error:
            benchmark.finish("interrupted" if isinstance(error, KeyboardInterrupt) else "blocked", reason=str(error))
            raise


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (TrialBlocked, OSError, ValueError) as error:
        record("blocked", reason=str(error))
        raise SystemExit(1)
    except KeyboardInterrupt:
        raise SystemExit(130)
