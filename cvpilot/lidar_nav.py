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

from course_benchmark import BENCHMARK_DIRECTORY, MODES, CourseBenchmark, read_events, run_summary
from course_map import (AXLE_TO_LIDAR, BODY_MM, CELL_MM, LapLine, Map, ParkingSpot, Pose, Registration,
                        arc_offsets, assemble, map_grid_payload, move, plan, scan_points, yaw_delta)
from course_obstacles import RoundObstacles
from course_speed import COUNTS_PER_MM, FORWARD_COAST_MM, SpeedCalibration, curvature, stopping_distance
from course_trial import TrialBlocked, fetch_scan, stationary
from mapped_course import FORWARD_RATE, LIVE_CLEARANCE_MM, FieldRun, live_arc_clear, record


DEFAULT_MAP = BENCHMARK_DIRECTORY.parent / "map.npz"
START_RADIUS_MM = 150
PREVIEW_MM = 180
PARK_APPROACH_MM = 420
LOCAL_STEERS = (0, -.32, .32, -.65, .65, -1, 1)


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

    def maintained(self, registration: Registration, rows) -> CourseEvidence:
        hits = np.zeros(self.values.shape, np.int32)
        through = np.zeros_like(hits)
        views = set()
        walls = registration.wall_normals[1]
        for row in rows:
            if row["event"] != "scan" or row["pose"] is None or row["registration_residual_mm"] > 20:
                continue
            pose = Pose(*row["pose"])
            view = round(pose.x / 160), round(pose.y / 160)
            if view in views:
                continue
            rate = row["chassis"]["measured_encoder_rate"] / COUNTS_PER_MM
            points = scan_points(row["frame"], rate, row["previous_steer"])
            radius = np.linalg.norm(points, axis=1)
            points = points[(radius > 250) & (radius < 2100)]
            if len(points) < 24:
                continue
            x, y, yaw = pose.lidar()
            a, b = math.cos(yaw), math.sin(yaw)
            indices, squared = registration._neighbors(points @ ((a, b), (-b, a)), np.array((x, y)))
            supported = points[walls[indices] & (squared <= (1.5 * CELL_MM)**2)]
            if len(supported) < 24:
                continue
            views.add(view)
            free, occupied = assemble([(x, y, yaw, supported)], self.origin, self.values.shape)
            hits += occupied
            through += (free != 0) & (occupied == 0)

        confirmed = (hits >= 3) & (hits > through)
        old_wall = np.zeros_like(self.values, dtype=bool)
        cells = np.rint((registration.surface[walls] - self.origin) / CELL_MM).astype(int)
        old_wall[cells[:, 1], cells[:, 0]] = True
        adjacent = cv2.dilate(confirmed.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
        moved = old_wall & (through >= 3) & (hits == 0) & adjacent
        if not moved.any() and not (confirmed & (self.values <= 0)).any():
            return self
        values = self.values.copy()
        values[moved] = -5
        values[confirmed] = np.maximum(5, values[confirmed])
        return CourseEvidence(values, self.origin)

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
        previous = self.last_fused
        if (math.hypot(pose.x - previous.x, pose.y - previous.y) < CELL_MM
                and abs(yaw_delta(pose.yaw, previous.yaw)) < math.radians(2.5)):
            return False
        self.evidence.observe(pose, [points])
        self.grid = self.evidence.grid()
        self.registration = Registration(self.grid)
        self.last_fused = pose
        return True


class Laps:
    def __init__(self, home: Pose, direction: int, target: int, *, gate: Pose | None = None):
        self.home, self.direction, self.target = home, direction, target
        self.gate = home if gate is None else gate
        self.previous = home
        self.turned = 0.0
        self.times: list[float] = []
        self.trace = [[home.x, home.y, home.yaw]]

    def along(self, pose: Pose) -> float:
        return (math.cos(self.gate.yaw) * (pose.x - self.gate.x)
                + math.sin(self.gate.yaw) * (pose.y - self.gate.y))

    def at_home(self, pose: Pose) -> bool:
        return self.near(self.home, pose)

    @staticmethod
    def near(mark: Pose, pose: Pose) -> bool:
        return (math.hypot(pose.x - mark.x, pose.y - mark.y) <= START_RADIUS_MM
                and abs(yaw_delta(pose.yaw, mark.yaw)) <= math.radians(25))

    def observe(self, pose: Pose, *, joining: bool = False) -> float | None:
        previous, self.previous = self.previous, pose
        self.turned += self.direction * yaw_delta(pose.yaw, previous.yaw)
        if math.hypot(pose.x - self.trace[-1][0], pose.y - self.trace[-1][1]) >= 8:
            self.trace.append([pose.x, pose.y, pose.yaw])
        before, after = self.along(previous), self.along(pose)
        if (joining or self.turned >= math.tau - math.radians(40)) and before < 0 <= after and self.near(self.gate, pose):
            return -before / (after - before)
        return None


class Preview:
    def __init__(self, slam: Slam, laps: Laps, mode: str, line: LapLine):
        self.slam, self.laps = slam, laps
        self.started = time.monotonic()
        self.last = -math.inf
        self.speed = []
        self.benchmark = {"mode": mode}
        self.grid = {}
        self.line = np.vstack((line.xy, line.xy[:1])).tolist()
        self.update_grid()

    def update_grid(self) -> None:
        grid = self.slam.grid
        self.grid = map_grid_payload(np.where(grid.occupied, 1, np.where(grid.free, -1, 0)), grid.origin)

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
                "trace": [sample[:2] for sample in self.laps.trace], "line": self.line,
                "gate": [self.laps.gate.x, self.laps.gate.y, self.laps.gate.yaw],
                "planned": [[point.x, point.y] for point in planned],
                "laps": len(self.laps.times), "target_laps": self.laps.target,
                "run": {"elapsed_ms": elapsed, "lap_ms": self.laps.times[-1] if self.laps.times else None,
                        "benchmark": self.benchmark,
                        "speed": self.speed, "peak_cnt_s": max(abs(p[2]) for p in self.speed),
                        "stops": {"planned": 0, "protection": int(status == "blocked")},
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

    def __init__(self, points: np.ndarray, recent=()):
        self.points = points
        free, occupied = assemble([(0, 0, 0, points)], self.origin, self.shape)
        if recent:
            views = [(*pose.project(AXLE_TO_LIDAR, 0), pose.yaw, cloud) for pose, cloud in recent]
            old_free, old_occupied = assemble([(x - AXLE_TO_LIDAR, y, yaw, cloud) for x, y, yaw, cloud in views],
                                             self.origin, self.shape)
            occupied |= old_occupied & (free == 0)
            free |= old_free
            for pose, _ in recent:
                cv2.fillConvexPoly(free, self.polygon(pose), 1)
        current_body = np.zeros(self.shape, np.uint8)
        cv2.fillConvexPoly(current_body, self.polygon(self.center), 1)
        self.blocked = ((free == 0) | (occupied != 0)) & (current_body == 0)

    def polygon(self, offset):
        corners = np.array([offset.project(x, y) for x, y in self.corners]) - (AXLE_TO_LIDAR, 0)
        return np.rint((corners - self.origin) / CELL_MM).astype(np.int32)

    def clear(self, length, steer, radii):
        swept = np.zeros(self.shape, np.uint8)
        for offset in arc_offsets(length, steer, radii):
            polygon = self.polygon(offset)
            if (polygon < 0).any() or (polygon >= self.shape[::-1]).any():
                return False
            cv2.fillConvexPoly(swept, polygon, 1)
        return (not (self.blocked & (swept != 0)).any()
                and live_arc_clear(self.points, length, steer, radii, margin=self.margin))


def relative_views(reference, rows, since, before):
    x, y, angle = reference.x, reference.y, reference.yaw
    c, s = math.cos(angle), math.sin(angle)
    return [(Pose(c*(p.x-x)+s*(p.y-y), -s*(p.x-x)+c*(p.y-y), yaw_delta(p.yaw, angle)), cloud)
            for stamp, p, cloud in rows if since <= stamp < before]


def local_drive(runner: FieldRun, points, desired: float, state: dict, calibration: SpeedCalibration | None,
                *, forward_rate: int = FORWARD_RATE, recent=(), speed_ceiling=math.inf,
                mapped=False, passage=None) -> tuple[float, int, float]:
    measured, target = state["measured_encoder_rate"], state["target_encoder_rate"]
    coast = FORWARD_COAST_MM if forward_rate <= FORWARD_RATE else 55
    braking = stopping_distance(max(forward_rate, abs(measured), abs(target)), coast=coast)
    curvature_limit = math.inf
    live_space = None

    def clear(travel, steer, *, passing=True):
        nonlocal live_space
        if mapped:
            return (runner.grid.arc_clear(runner.pose, travel, steer, passage if passing else None, runner.radii)
                    and live_arc_clear(points, travel, steer, runner.radii, margin=LIVE_CLEARANCE_MM))
        if runner.feasible(points, travel, steer, margin=LIVE_CLEARANCE_MM):
            return True
        if live_space is None:
            live_space = LiveForwardSpace(points, recent)
        return live_space.clear(travel, steer, runner.radii)

    if calibration is not None:
        braking, curvature_limit = calibration.current_limits(measured, target)
        if abs(measured) > calibration.bands[0].target and not clear(braking, runner.previous_steer, passing=False):
            raise TrialBlocked("The current speed has no verified braking arc")
    if not runner.registration_valid:
        raise TrialBlocked("Live LiDAR could not register to the mapped line")
    requested_bend = curvature(desired, runner.radii)
    bounded = desired
    if calibration is not None and requested_bend > curvature_limit:
        radius = runner.radii[0 if desired < 0 else 1]
        bounded = math.copysign(math.nextafter(curvature_limit * radius, 0), desired)
    choices = sorted(dict.fromkeys((desired, bounded, *LOCAL_STEERS)), key=lambda steer: abs(steer - desired))
    for travel in dict.fromkeys((max(braking, PREVIEW_MM), braking)):
        for steer in choices:
            bend = curvature(steer, runner.radii)
            if bend > curvature_limit or not clear(travel, steer):
                continue
            if calibration is None:
                return steer, int(min(forward_rate, speed_ceiling)), travel
            previous_bend = curvature(runner.previous_steer, runner.radii)
            planned = min(speed_ceiling, calibration.rate_for_curve(max(requested_bend, bend, previous_bend)))
            for rate in dict.fromkeys((planned, min(planned, calibration.bands[0].target))):
                preview = max(travel, calibration.target_band(rate).stopping)
                if clear(preview, steer):
                    return steer, rate, preview
    raise TrialBlocked("No forward arc with verified braking clearance")


def line_command(line: LapLine, runner: FieldRun, calibration: SpeedCalibration | None, pace, *,
                 finishing: bool = False, detour: bool = False):
    desired, lateral, heading, station = line.track(runner.pose, runner.radii)
    if lateral > 105 and not (detour and runner.grid.clear(runner.pose)):
        raise TrialBlocked("The chassis left the verified lap line")
    ceiling = pace[station] if pace is not None else math.inf
    remaining = line.length - line.stations[station]
    if finishing and calibration is not None:
        approach = PARK_APPROACH_MM if line.parking != line.start else 0
        ceiling = min(ceiling, calibration.rate_at_distance(max(0, remaining - approach)))
    return desired, lateral, math.degrees(heading), ceiling, remaining


def stationary_localization(source: Path, benchmark: CourseBenchmark):
    from a733_chassis_ws import daemon_request, reply_json

    initial = json.loads(reply_json(daemon_request("state")))
    if not stationary(initial):
        raise TrialBlocked("The chassis must start stationary")
    scans = acquire()
    for scan in scans:
        benchmark.emit("bootstrap_scan", frame=scan)
    slam, seed = load_slam(source, scans)
    runner = FieldRun(slam.grid, None, on_event=benchmark.emit)
    runner.registration = slam.registration
    runner.pose, runner.count = seed, initial["count"]
    points, state = runner.settle(initial=True, require_clear=False)
    if state["count"] != initial["count"] or not stationary(state):
        raise TrialBlocked("The chassis moved during LiDAR startup")
    return slam, runner, points, state


def parking_route(runner: FieldRun, points, spot: ParkingSpot, deadline: float):
    steps, _ = plan(
        runner.grid, runner.pose, spot, heuristic_weight=1, deadline=deadline,
        step_mm=45 if spot.distance(runner.pose) < 100 else 80,
        first_step=lambda travel, steer: runner.feasible(
            points, max(travel, stopping_distance(FORWARD_RATE)), steer, margin=LIVE_CLEARANCE_MM),
    )
    headings = [runner.pose.yaw, *(step.end.yaw for step in steps)]
    if abs(sum(yaw_delta(after, before) for before, after in zip(headings, headings[1:]))) >= math.tau - math.radians(50):
        return []
    return steps


def return_to_start(args, benchmark: CourseBenchmark) -> int:
    fitted = LapLine(args.line or DEFAULT_MAP.with_name("open-line.npz"))
    spot = ParkingSpot(fitted.parking)
    settled_spot = ParkingSpot(fitted.parking, radius_mm=70)
    if not benchmark.input_map.is_file():
        raise TrialBlocked("Returning to the starting position requires the saved map")
    slam, runner, points, initial = stationary_localization(benchmark.input_map, benchmark)
    start = runner.pose
    laps = Laps(spot.pose, fitted.direction, 0)
    laps.previous = start
    laps.trace = [[start.x, start.y, start.yaw]]
    runner.passage = spot
    steps = []
    if not settled_spot.reached(start):
        steps = parking_route(runner, points, spot, time.monotonic() + 4)
        if not steps:
            raise TrialBlocked("No direct mapped route to the starting position")
    benchmark.metadata.update(start_pose=laps.trace[0], planned_travel_mm=sum(step.travel for step in steps),
                              return_pose=[spot.pose.x, spot.pose.y, spot.pose.yaw])
    record("return_plan", travel_mm=benchmark.metadata["planned_travel_mm"], points=len(steps))
    if not args.execute:
        benchmark.finish("verified_return", parked=True)
        return 0

    def observe(pose, state):
        laps.observe(pose)
        return spot.reached(pose)

    state = initial
    reason = None
    if steps:
        runner.lock()
        try:
            state = runner.state()
            if not stationary(state) or state["count"] != initial["count"]:
                raise TrialBlocked("The chassis moved after planning the return")
            finish_by = time.monotonic() + min(args.seconds, 32)
            while steps and time.monotonic() < finish_by:
                before = state["count"]
                try:
                    runner.follow(steps, deadline=finish_by, on_progress=observe)
                except TrialBlocked as error:
                    reason = str(error)
                points, state = runner.settle(require_clear=False)
                if not stationary(state) or settled_spot.reached(runner.pose) or abs(state["count"] - before) < CELL_MM * COUNTS_PER_MM:
                    break
                steps = parking_route(runner, points, spot, min(finish_by, time.monotonic() + 3))
                if steps:
                    travel_mm = sum(step.travel for step in steps)
                    benchmark.metadata["planned_travel_mm"] += travel_mm
                    record("return_replan", travel_mm=travel_mm, points=len(steps))
        finally:
            runner.release()
    parked = stationary(state)
    status = "returned" if parked and settled_spot.reached(runner.pose) else "blocked"
    reason = None if status == "returned" else reason or "The chassis did not settle in the starting position"
    slam.evidence.save(benchmark.map, laps, runner.pose, status)
    if parked:
        slam.evidence.save(args.map, laps, runner.pose, status)
    finish_error = math.hypot(runner.pose.x - spot.pose.x, runner.pose.y - spot.pose.y)
    if status == "returned":
        benchmark.emit("finish_confirmation", count=state["count"], distance_mm=finish_error)
    report = benchmark.finish(status, parked=parked, laps=0, reason=reason,
                              travel_mm=abs(state["count"] - initial["count"]) / COUNTS_PER_MM,
                              finish_error_mm=finish_error)
    record("result", status=status, parked=parked, laps=0, reason=reason, recording_complete=report["recording_complete"])
    return 0 if status == "returned" and report["recording_complete"] else 1


def drive_laps(args, benchmark: CourseBenchmark) -> int:
    from a733_chassis_ws import DEFAULT_CONFIG

    if not benchmark.input_map.is_file() or args.line is None or not args.line.is_file():
        raise TrialBlocked("A lap run requires its saved map and fitted line")
    source = args.speed_calibration or args.line.with_suffix(".json")
    if args.benchmark == "rolling" and not source.is_file():
        raise TrialBlocked("A lap run requires the speed calibration for its fitted line")

    slam, runner, points, state = stationary_localization(benchmark.input_map, benchmark)
    initial = state
    start_pose = runner.pose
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
    obstacles = RoundObstacles(line, slam.registration, colored=args.colored_obstacles) if args.obstacles else None
    home = line.parking
    laps = Laps(home, 1 if args.direction == "ccw" else -1, args.laps, gate=line.start)
    dock = ParkingSpot(home) if line.parking != line.start else None
    dock_acceptance = ParkingSpot(home, radius_mm=70) if dock is not None else None
    dock_path = []
    if dock is not None:
        entry = int(np.searchsorted(line.stations, line.length - PARK_APPROACH_MM))
        dock_remaining = line.length - line.stations[entry]
        dock_origin = Pose(*line.xy[entry], line.yaw[entry])
        dock_path, _ = plan(slam.grid, dock_origin, dock, heuristic_weight=1, deadline=time.monotonic() + 3)
        if not dock_path:
            raise TrialBlocked("The fitted line has no mapped exit to the starting position")
        benchmark.metadata["parking_travel_mm"] = sum(step.travel for step in dock_path)
    laps.previous = start_pose
    laps.trace[0] = [start_pose.x, start_pose.y, start_pose.yaw]
    count_laps = laps.at_home(start_pose)
    if line.direction != laps.direction:
        raise TrialBlocked("The chassis must face the fitted line from its straight start")
    benchmark.metadata.update(start_pose=laps.trace[0], target_laps=args.laps, direction=args.direction,
                              target_rate_cnt_s=args.speed,
                              chassis_sha256=sha256(DEFAULT_CONFIG.read_bytes()).hexdigest())
    if obstacles is not None:
        benchmark.metadata["obstacle_mode"] = "colored" if args.colored_obstacles else "avoid"
    calibration = None
    if args.benchmark == "rolling":
        stored = benchmark.directory / "speed-calibration.json"
        data = source.read_bytes()
        stored.write_bytes(data)
        benchmark.metadata["speed_calibration_sha256"] = sha256(data).hexdigest()
        calibration = SpeedCalibration.load(stored, DEFAULT_CONFIG, runner.max_rate, mapped_line=True)
        calibration.check_line(benchmark.metadata["line_sha256"], line.length)

    def obstacle_command(desired, remaining, ceiling, pose):
        if obstacles is None:
            return desired, ceiling, None
        for item in obstacles.observe(runner.scan, pose):
            benchmark.emit("obstacle", lap=len(laps.times)+1, x_mm=item.x, y_mm=item.y, color=item.color)
        steer, distance, passage = obstacles.ahead(pose, line.length - remaining, runner.scan["sequence"],
                                                  runner.radii, desired)
        if calibration is not None and math.isfinite(distance):
            ceiling = min(ceiling, calibration.rate_at_distance(max(0, distance - 400)))
        elif distance <= 450:
            ceiling = min(ceiling, 650)
        return steer, ceiling, passage

    pace = None
    launch_rate = args.speed
    if calibration is not None:
        pace = calibration.plan_line(line.stations, line.bends, line.length)
        benchmark.metadata["target_rate_cnt_s"] = calibration.bands[-1].target
        launch_rate = calibration.bands[0].target
    desired, _, heading, ceiling, remaining = line_command(line, runner, calibration, pace)
    desired, ceiling, passage = obstacle_command(desired, remaining, ceiling, start_pose)
    if not count_laps and heading > 25:
        raise TrialBlocked("The chassis must face the fitted line from its straight start")
    local_drive(runner, points, desired, state, calibration, forward_rate=args.speed,
                speed_ceiling=min(ceiling, launch_rate), mapped=obstacles is not None, passage=passage)
    if not args.execute:
        benchmark.finish("verified_departure", parked=True, laps=0)
        return 0

    preview = Preview(slam, laps, args.benchmark, line)
    preview.benchmark["run_id"] = benchmark.directory.name
    status, reason = "blocked", "The lap time limit expired"
    runner.lock()
    previous_ns = runner.scan.get("scan_monotonic_ns") or time.monotonic_ns()
    last_crossing = None
    parked = False
    docked = False
    recent_scans = deque(maxlen=5)
    relative_pose = Pose(0, 0, 0)
    last_count = initial["count"]

    def record_docking_pose(pose, _state):
        laps.observe(pose)
        return dock_acceptance.reached(pose)

    try:
        current = runner.state()
        if not stationary(current) or current["count"] != initial["count"]:
            raise TrialBlocked("The chassis moved after the departure check")
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            result = runner.next_scan(min(deadline, time.monotonic() + .24), require_clear=False)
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
            crossing = laps.observe(pose, joining=not count_laps)
            if crossing is not None and last_crossing is not None and previous_ns < stamp:
                if dock is not None and len(laps.times) == laps.target - 1:
                    raise TrialBlocked("The final lap did not connect to the starting position")
                crossing_ns = previous_ns + round(crossing * (stamp - previous_ns))
                duration = round((crossing_ns - last_crossing) / 1e6, 3)
                laps.turned = laps.turned - math.tau if count_laps else 0.0
                last_crossing = crossing_ns
                if count_laps:
                    laps.times.append(duration)
                    benchmark.emit("lap", lap=len(laps.times), lap_ms=duration, crossing_monotonic_ns=crossing_ns)
                    if len(laps.times) == laps.target:
                        status, reason = "lap_completed", None
                        break
                count_laps = True
            previous_ns = stamp
            finishing = len(laps.times) == laps.target - 1 and laps.turned > 5
            desired, lateral, heading, speed_ceiling, remaining = line_command(
                line, runner, calibration, pace, finishing=finishing, detour=obstacles is not None)
            desired, speed_ceiling, passage = obstacle_command(desired, remaining, speed_ceiling, pose)
            if calibration is not None:
                departure_mm = max(0, state["count"] - initial["count"]) / COUNTS_PER_MM
                speed_ceiling = min(speed_ceiling, calibration.rate_at_distance(departure_mm))
            if finishing and dock is not None and remaining <= dock_remaining:
                runner.passage = dock
                runner.follow(dock_path, deadline=deadline, on_progress=record_docking_pose,
                              origin=dock_origin, initial_scan=(points, state, valid))
                docked = True
                if not dock_acceptance.reached(runner.pose):
                    raise TrialBlocked("The final lap did not reach the starting position")
                finish_ns = runner.scan["scan_monotonic_ns"]
                duration = round((finish_ns - last_crossing) / 1e6, 3)
                laps.times.append(duration)
                benchmark.emit("lap", lap=len(laps.times), lap_ms=duration, crossing_monotonic_ns=finish_ns)
                status, reason = "lap_completed", None
                break
            benchmark.emit("tracking", lateral_error_mm=lateral, heading_error_deg=heading,
                           speed_error_cnt_s=abs(state["measured_encoder_rate"] - state["target_encoder_rate"]))
            if calibration is not None:
                calibration.check_chassis()
            started = time.monotonic_ns()
            recent = relative_views(relative_pose, recent_scans, stamp - 1_200_000_000, stamp)
            if not recent_scans or stamp - recent_scans[-1][0] >= 185_000_000:
                recent_scans.append((stamp, relative_pose, points))
            steer, rate, travel = local_drive(runner, points, desired, state, calibration, forward_rate=args.speed,
                                             recent=recent, speed_ceiling=speed_ceiling, mapped=obstacles is not None,
                                             passage=passage)
            benchmark.emit("planning_result", source="rolling", submitted_ns=started, desired_steer=desired,
                           steer=steer, target_cnt_s=rate, travel_mm=travel)
            if time.monotonic() >= min(valid, deadline):
                continue
            runner.drive(steer, rate, min(valid, deadline))
            if last_crossing is None:
                last_crossing = runner.control.command_sent_ns or time.monotonic_ns()
            preview.publish(pose, state, "running", steer=steer, travel=travel, radii=runner.radii)
    except (TrialBlocked, OSError, ValueError) as error:
        status, reason = "blocked", str(error)
    except KeyboardInterrupt:
        status, reason = "interrupted", "Stopped by the local operator"
    finally:
        try:
            if not docked:
                runner.halt(hold_steering=True)
            _, state = runner.settle(require_clear=False)
            parked = stationary(state)
        except (TrialBlocked, OSError, ValueError) as error:
            status, reason = "blocked", str(error)
        finally:
            runner.release()
    if status == "lap_completed" and (not parked or not laps.at_home(runner.pose) or
                                     (dock_acceptance is not None and not dock_acceptance.reached(runner.pose))):
        status, reason = "blocked", "The chassis did not stop in the start area"
    if status == "lap_completed":
        benchmark.emit("finish_confirmation", count=state["count"],
                       distance_mm=math.hypot(runner.pose.x - home.x, runner.pose.y - home.y))
    if obstacles is not None:
        benchmark.metadata["obstacles"] = obstacles.summary()
    report = benchmark.finish(status, parked=parked, laps=len(laps.times), reason=reason,
                              stops={"planned": 0, "protection": int(status == "blocked")})
    if status == "lap_completed" and report["recording_complete"] and args.reference is None:
        updated = slam.evidence.maintained(slam.registration, read_events(benchmark.trace))
        if updated is not slam.evidence:
            grid = updated.grid(margin=35)
            if grid.clear(home) and line.clears(grid):
                slam.evidence, slam.grid = updated, grid
                preview.update_grid()
    slam.evidence.save(benchmark.map, laps, runner.pose, status)
    if parked and args.reference is None:
        slam.evidence.save(args.map, laps, runner.pose, status)
    preview.benchmark.update(metrics=report["metrics"], recording_complete=report["recording_complete"],
                             lap_times_ms=laps.times, lap_average_cnt_s=report["lap_average_cnt_s"], parked=parked,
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
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--map", type=Path, default=DEFAULT_MAP)
    source.add_argument("--reference", type=Path, metavar="RUN", help="Repeat a run from its archived input map and lap line")
    parser.add_argument("--direction", choices=("ccw", "cw"))
    parser.add_argument("--laps", type=int)
    parser.add_argument("--seconds", type=float, default=300)
    parser.add_argument("--speed", type=int, default=FORWARD_RATE, metavar="CNT/S",
                        help="Encoder target for a fixed-speed run (up to 1000)")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--benchmark", choices=MODES, default="rolling")
    parser.add_argument("--benchmark-directory", type=Path, default=BENCHMARK_DIRECTORY)
    parser.add_argument("--speed-calibration", type=Path)
    parser.add_argument("--line", type=Path, help="Use a fitted lap line and its adjacent speed calibration")
    parser.add_argument("--obstacles", action="store_true", help="Register obstacles in this run on the fitted line")
    parser.add_argument("--colored-obstacles", action="store_true", help="Require the passing side for colored markers")
    parser.add_argument("--return-to-start", action="store_true", help="Plan directly to the saved starting position")
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path, help="Save the replayed map")
    args = parser.parse_args()
    if args.replay is not None:
        return replay(args.replay, args.output)
    reference = {}
    if args.reference is not None:
        if args.return_to_start:
            parser.error("--reference is for lap benchmarks")
        reference = run_summary(args.reference)
        if not reference.get("map_sha256"):
            raise TrialBlocked("The reference run has no archived input map")
        args.map = args.reference / "input-map.npz"
        if args.line is None:
            if reference.get("line_sha256"):
                args.line = args.reference / "line.npz"
                if sha256(args.line.read_bytes()).hexdigest() != reference["line_sha256"]:
                    raise TrialBlocked("The archived lap line has changed")
            archived_profile = args.reference / "speed-calibration.json"
            if args.speed_calibration is None and archived_profile.is_file():
                args.speed_calibration = archived_profile
    if args.line is None:
        args.line = DEFAULT_MAP.with_name("open-line.npz")
    args.direction = args.direction or reference.get("direction") or "ccw"
    if args.laps is None:
        args.laps = reference.get("target_laps") or 3
    if args.direction not in ("ccw", "cw"):
        parser.error("A run needs a valid course direction")
    if type(args.laps) is not int or args.laps < 1 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("A run needs a positive lap count and time limit")
    if not 0 < args.speed <= 1000:
        parser.error("A fixed encoder target must be between 1 and 1000 cnt/s")
    if args.colored_obstacles and not args.obstacles:
        parser.error("--colored-obstacles requires --obstacles")
    if args.obstacles and args.return_to_start:
        parser.error("--obstacles is for lap runs")
    import fcntl

    with Path("/run/pi-tractor-lidar-navigation.lock").open("w", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise TrialBlocked("Another LiDAR run holds the navigation lock") from error
        mode = "return" if args.return_to_start else args.benchmark
        benchmark = CourseBenchmark(args.benchmark_directory, args.map, mode, execute=args.execute)
        record("benchmark", directory=str(benchmark.directory))
        try:
            if reference and benchmark.metadata["map_sha256"] != reference["map_sha256"]:
                raise TrialBlocked("The archived input map has changed")
            return return_to_start(args, benchmark) if args.return_to_start else drive_laps(args, benchmark)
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
