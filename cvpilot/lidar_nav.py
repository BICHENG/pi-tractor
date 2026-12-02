#!/usr/bin/env python3
"""Map the track and navigate a lap from the board's LiDAR scans."""

from __future__ import annotations

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from dataclasses import dataclass
from functools import cache
from hashlib import sha256
from itertools import count
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
from threading import Event, Thread
import time
from typing import Callable, Sequence

import cv2
import numpy as np

from course_benchmark import BENCHMARK_DIRECTORY, MODES, CourseBenchmark, record_plan
from course_map import (AXLE_TO_LIDAR, BODY_MM, CELL_MM, REVERSE_RADII, Map, Pose, Primitive, Registration,
                        assemble, move, plan, scan_points, yaw_delta)
from course_route import CourseGate, CourseRoute
from course_speed import DEFAULT_CALIBRATION, SpeedCalibration
from course_trial import TrialBlocked, fetch_scan, stationary
from mapped_course import (FORWARD_LOOKAHEAD_MM, FORWARD_RATE, FORWARD_STOP_MM, LIVE_CLEARANCE_MM, REVERSE_COMMAND_S, REVERSE_DISTANCE_MM,
                           FieldRun, check_reverse_sweep, choose_path, live_arc_clear, record, verify_reverse_exit)


REVERSE_BRAKE_MM = 50
REVERSE_LAP_SECONDS = 1.0
STARTING_GATES = 3
CONTINUATION_GATES = 2
COURSE_PLAN_WINDOW_S = 4.0


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float
    radius: float = 85

    def allows(self, pose: Pose) -> bool:
        return True

    def reached(self, pose: Pose) -> bool:
        return (math.hypot(pose.x - self.x, pose.y - self.y) <= self.radius
                and abs(yaw_delta(pose.yaw, self.yaw)) <= math.radians(23))

    def distance(self, pose: Pose) -> float:
        return math.hypot(pose.x - self.x, pose.y - self.y) + 155 * abs(yaw_delta(pose.yaw, self.yaw))

    def has_clear_pose(self, grid: Map) -> bool:
        extent = CELL_MM * int(self.radius // CELL_MM)
        offsets = range(-extent, extent + 1, CELL_MM)
        headings = (self.yaw, self.yaw - math.pi/12, self.yaw + math.pi/12)
        return any(grid.clear(Pose(self.x+dx, self.y+dy, yaw))
                   for dx in offsets for dy in offsets if math.hypot(dx, dy) <= self.radius
                   for yaw in headings)


@dataclass(frozen=True)
class WaypointGroup:
    waypoints: tuple[Waypoint, ...]

    def allows(self, pose: Pose) -> bool:
        return True

    def reached(self, pose: Pose) -> bool:
        return any(target.reached(pose) for target in self.waypoints)

    def distance(self, pose: Pose) -> float:
        return min(target.distance(pose) for target in self.waypoints)


@dataclass(frozen=True)
class GatePassage:
    gate: CourseGate
    grid: Map
    radii: tuple[float, float]
    onward: Callable[[Pose], bool] | None = None

    def allows(self, pose: Pose) -> bool:
        return True

    def reached(self, pose: Pose) -> bool:
        return (self.gate.contains(pose)
                and (self.gate.finish or self.grid.arc_clear(pose, 85, 0, self, self.radii))
                and (self.onward is None or self.onward(pose)))

    def distance(self, pose: Pose) -> float:
        return self.gate.distance(pose)


def longitudinal(pose, axis):
    a, b = math.cos(axis), math.sin(axis)
    return a * pose.x + b * pose.y, -b * pose.x + a * pose.y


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
        points = center[hits >= 2]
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

    def save(self, path: Path, lap, pose: Pose, status: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".npz.tmp")
        route = lap.route
        saved_route = {} if route is None else {"route_reference": route.reference, "route_gate": route.index}
        with tmp.open("wb") as stream:
            np.savez_compressed(stream, evidence=self.values, origin=self.origin, resolution_mm=CELL_MM,
                               initial=[lap.home.x, lap.home.y, lap.home.yaw], pose=[pose.x, pose.y, pose.yaw],
                               axis=lap.axis, direction=lap.direction, turns=lap.turns, trace=lap.trace,
                               reverse_seconds=lap.reverse_seconds, walls=np.asarray(lap.walls), status=status,
                               **saved_route)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)


class MapPreview:
    live_path = Path("/run/pi-tractor-lidar-map.json")
    saved_path = Path("/var/lib/pi-tractor/course/latest-map.json")

    def __init__(self, evidence: CourseEvidence, lap):
        self.lap = lap
        self.grid = {}
        self.path = []
        self.status = "parked"
        self.next_publish = 0.0
        self.started_at: float | None = None
        self.ended_at: float | None = None
        self.lap_crossing_ms: int | None = None
        self.lap_ms: int | None = None
        self.whole_lap = False
        self.speed = deque(maxlen=1500)
        self.speed_bucket: int | None = None
        self.peak_cnt_s = 0
        self.stop_counts = {"planned": 0, "protection": 0}
        self.last_stop = None
        self.benchmark = None
        self.update_grid(evidence)

    def start_run(self, state: dict, *, whole_lap: bool) -> None:
        self.started_at = time.monotonic()
        self.whole_lap = whole_lap
        self.sample_chassis(state)

    def elapsed_ms(self, now: float) -> int:
        assert self.started_at is not None
        return round(1000 * ((self.ended_at if self.ended_at is not None else now) - self.started_at))

    def sample_chassis(self, state: dict, *, force: bool = False) -> None:
        if self.started_at is None or self.ended_at is not None or state.get("status") != "ok":
            return
        target, measured = state.get("target_encoder_rate"), state.get("measured_encoder_rate")
        if not all(isinstance(value, (float, int)) and math.isfinite(value) for value in (target, measured)):
            return
        elapsed = self.elapsed_ms(time.monotonic())
        target, measured = round(target), round(measured)
        sample = (elapsed, target, measured)
        self.peak_cnt_s = max(self.peak_cnt_s, abs(measured))
        bucket = elapsed // 200
        if force or not self.speed or target != self.speed[-1][1]:
            self.speed.append(sample)
            self.speed_bucket = None
        elif self.speed_bucket != bucket:
            self.speed.append(sample)
            self.speed_bucket = bucket
        elif abs(measured) > abs(self.speed[-1][2]):
            self.speed[-1] = sample

    def note_stop(self, kind: str, reason: str | None = None, *, moved: bool = False) -> None:
        if self.started_at is None:
            return
        if moved and kind in ("waypoint", "reverse"):
            self.stop_counts["planned"] += 1
        if moved and kind in ("replan", "blocked"):
            self.stop_counts["protection"] += 1
        self.last_stop = {"kind": kind, "reason": reason, "elapsed_ms": self.elapsed_ms(time.monotonic())}

    def crossed_lap(self) -> None:
        if self.started_at is not None and self.whole_lap and self.lap_crossing_ms is None:
            self.lap_crossing_ms = self.elapsed_ms(time.monotonic())

    def finish_run(self, *, completed: bool = False) -> None:
        if self.started_at is not None and self.ended_at is None:
            if completed:
                self.crossed_lap()
                self.lap_ms = self.lap_crossing_ms
            self.ended_at = time.monotonic()

    def update_grid(self, evidence: CourseEvidence) -> None:
        iy, ix = np.nonzero(evidence.values)
        x, y = max(0, int(ix.min()) - 2), max(0, int(iy.min()) - 2)
        cells = np.sign(evidence.values[y:int(iy.max())+3, x:int(ix.max())+3])
        data = cells.ravel()
        boundaries = np.r_[0, np.flatnonzero(data[1:] != data[:-1])+1, len(data)]
        runs = np.column_stack((data[boundaries[:-1]], np.diff(boundaries))).reshape(-1).tolist()
        self.grid = {"width": int(cells.shape[1]), "height": int(cells.shape[0]), "mm": CELL_MM,
                     "origin": [evidence.origin[0] + x*CELL_MM, evidence.origin[1] + y*CELL_MM],
                     "runs": runs}

    def set_path(self, start: Pose, path: Sequence[Primitive], radii, *, append: bool = False) -> None:
        self.next_publish = 0.0
        if not append:
            self.path = [[round(start.x, 1), round(start.y, 1)]]
        for step in path:
            model = REVERSE_RADII if step.travel < 0 else radii
            for distance in np.linspace(0, step.travel, max(3, int(abs(step.travel) / 35) + 2))[1:]:
                pose = move(start, float(distance), step.steer, model)
                self.path.append([round(pose.x, 1), round(pose.y, 1)])
            start = step.end

    def publish(self, pose: Pose, *, checkpoint: bool = False) -> None:
        now = time.monotonic()
        if not checkpoint and now < self.next_publish:
            return
        self.next_publish = now + .25
        sample = self.lap.trace[::max(1, math.ceil(len(self.lap.trace) / 1800))]
        payload = {
            "status": self.status, "updated_ms": time.time_ns() // 1_000_000,
            "turns": self.lap.turns, "laps": int(self.status == "lap_completed"),
            "grid": self.grid, "start": [float(self.lap.home.x), float(self.lap.home.y)],
            "pose": [round(float(pose.x), 1), round(float(pose.y), 1), round(float(pose.yaw), 5)],
            "trace": [[round(float(p[0]), 1), round(float(p[1]), 1)] for p in sample],
            "planned": self.path if self.status == "running" else [],
        }
        if self.started_at is not None:
            route = self.lap.route
            payload["run"] = {
                "elapsed_ms": self.elapsed_ms(now), "lap_ms": self.lap_ms,
                "gates": [route.index, len(route.gates)] if route is not None else None,
                "stops": self.stop_counts, "last_stop": self.last_stop, "speed": list(self.speed),
                "peak_cnt_s": self.peak_cnt_s,
            }
            if self.benchmark is not None:
                payload["run"]["benchmark"] = self.benchmark
        body = json.dumps(payload, separators=(",", ":"))
        for path in (self.live_path, self.saved_path) if checkpoint else (self.live_path,):
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                tmp = path.with_name(f".{path.name}.{os.getpid()}")
                tmp.write_text(body, encoding="utf-8")
                os.replace(tmp, path)
            except OSError:
                pass


class Lap:
    def __init__(self, home: Pose, axis: float, direction: int):
        self.home = home
        self.axis = axis
        self.direction = direction
        self.turns = 0
        self.reverse_seconds = 0.0
        self.trace = [[home.x, home.y, home.yaw]]
        self.walls = []
        self.outer = None
        self.route: CourseRoute | None = None

    @property
    def heading(self) -> float:
        return yaw_delta(self.axis + self.direction * (self.turns % 4) * math.pi / 2, 0)

    def add(self, pose: Pose) -> None:
        if math.hypot(self.trace[-1][0] - pose.x, self.trace[-1][1] - pose.y) >= 8:
            self.trace.append([pose.x, pose.y, pose.yaw])

    def done(self, pose: Pose) -> bool:
        if self.route is not None:
            return self.route.done(pose, self.trace)
        spent = sum(math.dist(a[:2], b[:2]) for a, b in zip(self.trace, self.trace[1:]))
        front, side = longitudinal(Pose(pose.x-self.home.x, pose.y-self.home.y, pose.yaw), self.axis)
        return (self.turns >= 4 and spent >= 2500 and 0 <= front <= 300 and abs(side) <= 260
                and abs(yaw_delta(pose.yaw, self.home.yaw)) <= math.radians(25))

    def note_corner(self, pose: Pose, course: dict) -> None:
        if self.turns >= 4:
            return
        heading = self.heading
        outgoing = heading + self.direction * math.pi / 2
        outer_wall = course["right" if self.direction > 0 else "left"]
        if outer_wall is None or abs(yaw_delta(pose.yaw, outgoing)) > math.radians(22):
            return
        wall_yaw = pose.yaw + math.radians(outer_wall["heading_deg"])
        if abs(yaw_delta(wall_yaw, outgoing)) > math.radians(18):
            return
        for x, y, yaw in reversed(self.trace):
            if abs(yaw_delta(yaw, heading)) <= math.radians(25):
                displacement = Pose(pose.x-x, pose.y-y, pose.yaw)
                if longitudinal(displacement, outgoing)[0] >= 180:
                    self.turns += 1
                    self.outer = None
                    record("corner", count=self.turns, pose=[float(pose.x), float(pose.y), float(pose.yaw)])
                return

    def update_walls(self, pose: Pose, course: dict) -> None:
        x, y, _ = pose.lidar()
        lidar = Pose(x, y, pose.yaw)
        self.walls.extend([(lidar.project(x0, y0), lidar.project(x1, y1)) for x0, y0, x1, y1 in course["segments"]])
        self.walls = self.walls[-160:]

    def candidates(self, pose: Pose, radii):
        heading = self.heading
        s, t = longitudinal(pose, heading)
        a, b = math.cos(heading), math.sin(heading)

        def waypoint(ds, dt, yaw=heading, radius=85):
            return Waypoint(a * ds - b * dt, b * ds + a * dt, yaw, radius)

        def project(p):
            x, y = p
            return a*x + b*y, -b*x + a*y

        sides, fronts = [], []
        segments = [(project(p), project(q)) for p, q in self.walls]
        for (s0, t0), (s1, t1) in segments:
            ds, dt = s1-s0, t1-t0
            if abs(ds) >= 460 and abs(dt) < .25*abs(ds) and min(s0, s1)-180 <= s <= max(s0, s1)+130:
                intercept = t0 + (s-s0)*dt/ds
                if 170 < self.direction*(t - intercept) < 890:
                    sides.append(intercept)
        if sides:
            side = min(sides, key=lambda value: abs(t-value))
            self.outer = side if self.outer is None else .25*side + .75*self.outer
        outer = self.outer if self.outer is not None else t-self.direction*335
        for (s0, t0), (s1, t1) in segments:
            ds, dt = s1-s0, t1-t0
            if (abs(dt) >= 470 and abs(ds) < .27*abs(dt)
                    and min(t0,t1)-105 <= t <= max(t0,t1)+105
                    and min(abs(t0-outer), abs(t1-outer)) < 330):
                distance = s0 + (t-t0)*ds/dt - s
                if distance > 100:
                    fronts.append(distance)
        ahead = min(fronts, default=math.inf)
        radius = radii[0] if self.direction > 0 else radii[1]
        _, nose, side = BODY_MM
        turn_reserve = math.hypot(radius + side, nose) + 45
        if self.turns < 4 and ahead <= turn_reserve + 380:
            turn_yaw = heading + self.direction * math.pi/2
            for follow in (530, 440, 665):
                for offset in (390, 320, 475, 195, 255):
                    yield waypoint(s+ahead-offset, t+self.direction*follow, turn_yaw, radius=90), True
        if self.turns >= 4:
            home_s, home_t = longitudinal(self.home, heading)
            if -90 <= home_s-s < 700 and abs(home_t-t) < 550:
                x, y = self.home.project(145, 0)
                yield Waypoint(x, y, self.home.yaw, radius=95), False
                return
        available = ahead - turn_reserve
        distances = dict.fromkeys(min(distance, available) for distance in (675, 515, 380, 235))
        # Sample both sides of a narrowed corridor so a blocked centerline can be bypassed.
        for dist in distances:
            if dist >= 130:
                for offset in (370, 450, 305, 535, 235, 610, 200, 680):
                    yield waypoint(s+dist, outer+self.direction*offset), False


def acquire() -> tuple[dict, list[np.ndarray]]:
    samples = []
    sequence = -1
    until = time.monotonic() + 6
    while len(samples) < 10 and time.monotonic() < until:
        scan, _ = fetch_scan()
        if scan and scan["sequence"] != sequence:
            if scan.get("course") is None:
                raise TrialBlocked("LiDAR orientation is uncalibrated")
            sequence = scan["sequence"]
            samples.append(scan_points(scan))
        time.sleep(.018)
    if len(samples) < 10:
        raise TrialBlocked("Could not acquire ten complete LiDAR sweeps")
    return scan, samples


def corner_arc(grid: Map, start: Pose, waypoint: Waypoint, direction: int, radii, first_step):
    angle = direction * yaw_delta(waypoint.yaw, start.yaw)
    if not math.radians(10) <= angle <= math.radians(115):
        return None
    radius = radii[0] if direction > 0 else radii[1]
    for lead in (0, 60, 120, 195, 295):
        first = move(start, lead, 0, radii)
        for fraction in (1, .86):
            steer = -direction * fraction
            arc = radius * angle / fraction
            if not first_step(lead or arc, 0 if lead else steer):
                continue
            bend = move(first, arc, steer, radii)
            tail = 120
            exit_pose = move(bend, tail, 0, radii)
            if math.hypot(exit_pose.x - waypoint.x, exit_pose.y - waypoint.y) > 235:
                continue
            goal = Waypoint(exit_pose.x, exit_pose.y, waypoint.yaw)
            if (grid.arc_clear(start, lead, 0, goal, radii)
                    and grid.arc_clear(first, arc, steer, goal, radii)
                    and grid.arc_clear(bend, tail, 0, goal, radii)):
                path = [Primitive(first, lead, 0)] if lead else []
                path.extend((Primitive(bend, arc, steer), Primitive(exit_pose, tail, 0)))
                return goal, True, path
    return None


def forward_sweep(grid: Map, start: Pose, radii, points: np.ndarray, travel: float, steer: float) -> bool:
    sweep = max(FORWARD_STOP_MM, min(FORWARD_LOOKAHEAD_MM, travel))
    target = Waypoint(start.x, start.y, start.yaw)
    return (grid.arc_clear(start, sweep, steer, target, radii)
            and live_arc_clear(points, sweep, steer, radii, margin=LIVE_CLEARANCE_MM))


def straight_progress(grid: Map, start: Pose, target: Waypoint, radii, points: np.ndarray) -> Primitive | None:
    delta = Pose(target.x - start.x, target.y - start.y, target.yaw)
    ahead, side = longitudinal(delta, start.yaw)
    if ahead < 320:
        return None
    bearing = math.atan2(side, ahead)
    chord = math.hypot(ahead, side)
    radius = radii[0] if side > 0 else radii[1]
    steer = -2 * radius * side / chord**2
    if abs(steer) > .65:
        return None
    distance = chord * bearing / math.sin(bearing) if abs(bearing) > 1e-6 else chord
    end = move(start, distance, steer, radii)
    if (target.reached(end) and grid.arc_clear(start, distance, steer, target, radii)
            and live_arc_clear(points, distance, steer, radii, margin=LIVE_CLEARANCE_MM)):
        return Primitive(end, distance, steer)
    return None


def map_points(points: np.ndarray, pose: Pose) -> np.ndarray:
    x, y, yaw = pose.lidar()
    a, b = math.cos(yaw), math.sin(yaw)
    return points @ ((a, b), (-b, a)) + (x, y)


def lidar_points(points: np.ndarray, pose: Pose) -> np.ndarray:
    x, y, yaw = pose.lidar()
    a, b = math.cos(yaw), math.sin(yaw)
    return (points - (x, y)) @ ((a, -b), (b, a))


def live_path_clear(points: np.ndarray, start: Pose, path: list[Primitive], radii) -> bool:
    hits = map_points(points, start)
    for step in path:
        if not live_arc_clear(lidar_points(hits, start), step.travel, step.steer, radii, margin=LIVE_CLEARANCE_MM):
            return False
        start = step.end
    return True


def live_planning_grid(grid: Map, pose: Pose, points: np.ndarray) -> Map:
    observed = grid.with_obstacles(map_points(points, pose))
    # A near return can round into the parked footprint. The exact live checks still cover that case.
    return observed if observed.clear(pose) else grid


def clearance_cost(grid: Map) -> np.ndarray:
    obstacle_distance = cv2.distanceTransform((~grid.occupied).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_5)
    half_width_cells = BODY_MM[2] / CELL_MM
    return 2 * np.square(np.maximum(0, (2 * half_width_cells - obstacle_distance) / half_width_cells))


def plan_course_gate(grid: Map, pose: Pose, gates: tuple[CourseGate, ...], index: int, radii, points: np.ndarray, *,
                     max_nodes: int = 26000, deadline: float = math.inf):
    if not live_arc_clear(points, 0, 0, radii, margin=LIVE_CLEARANCE_MM):
        raise TrialBlocked("Live LiDAR blocks the route segment start")
    gate = gates[index]
    cost = clearance_cost(grid)
    following = None if gate.finish else GatePassage(gates[index+1], grid, radii)

    @cache
    def onward(pose: Pose) -> bool:
        path, _ = plan(grid, pose, following, radii=radii, step_mm=65, max_nodes=3500,
                       heuristic_weight=1.55, clearance_cost=cost, deadline=deadline)
        return bool(path)

    @cache
    def first_step(travel: float, steer: float) -> bool:
        return forward_sweep(grid, pose, radii, points, travel, steer)

    passage = GatePassage(gate, grid, radii, onward if following is not None else None)
    for step in (65, 48, 85):
        path, _ = plan(grid, pose, passage, radii=radii, step_mm=step, max_nodes=max_nodes,
                       heuristic_weight=1.65, first_step=first_step, clearance_cost=cost, deadline=deadline)
        if time.monotonic() >= deadline:
            raise TrialBlocked("The route planning deadline expired")
        if path and live_path_clear(points, pose, path, radii):
            end = path[-1].end
            corner = bool(abs(yaw_delta(end.yaw, pose.yaw)) > math.pi/4)
            return Waypoint(end.x, end.y, end.yaw, radius=26), corner, path
    raise TrialBlocked("No swept path through the next two saved course gates")


def plan_saved_course(grid: Map, pose: Pose, route: CourseRoute, radii, points: np.ndarray, *, max_nodes: int = 26000):
    return plan_course_gate(live_planning_grid(grid, pose, points), pose, route.gates, route.index,
                            radii, points, max_nodes=max_nodes)


@dataclass(frozen=True)
class CourseWindow:
    start: Pose
    first_gate: int
    next_gate: int
    target: Waypoint
    corner: bool
    path: tuple[Primitive, ...]
    limited_by: str = ""


def plan_course_window(grid: Map, pose: Pose, gates: tuple[CourseGate, ...], first_gate: int, radii,
                       points: np.ndarray, deadline: float, *, gate_count: int) -> CourseWindow:
    now = time.monotonic()
    if now >= deadline:
        raise TrialBlocked("The route planning deadline expired")
    deadline = min(deadline, now + COURSE_PLAN_WINDOW_S)
    grid = live_planning_grid(grid, pose, points)
    through = min(len(gates), first_gate + gate_count, first_gate + STARTING_GATES)
    if through > first_gate + 1:
        cost = clearance_cost(grid)

        @cache
        def first_step(travel: float, steer: float) -> bool:
            return forward_sweep(grid, pose, radii, points, travel, steer)

        # The search carries the last confirmed crossing, so the route cannot skip a gate.
        next_pose = gates[first_gate].pose
        sharp_turn = abs(yaw_delta(next_pose.yaw, pose.yaw)) >= math.pi / 3
        distant_gate = math.hypot(next_pose.x - pose.x, next_pose.y - pose.y) >= 650
        ends = range(through - 1, first_gate - 1, -1)
        if sharp_turn:
            # Establish the turn first. The rolling worker can extend it as the car approaches.
            ends = (first_gate, *range(through - 1, first_gate, -1))
        for last in ends:
            gate = gates[last]
            distance = math.hypot(gate.pose.x - pose.x, gate.pose.y - pose.y)
            next_gate_only = last == first_gate
            if next_gate_only and sharp_turn and distance >= 400:
                trials = ((145, 3.25), (90, 1.4), (52, 1.5))
            elif next_gate_only and distant_gate:
                trials = ((145, 2.65), (125, 1.55), (52, 2.0))
            elif next_gate_only:
                trials = ((125, 1.55), (100, 2.0), (52, 2.0)) if distance >= 400 else ((52, 2.0),)
            else:
                # Start rolling on two reachable gates if checking a third would delay departure.
                trials = ((90, .45),) if last > first_gate + 1 or distant_gate else ((90, .45), (52, 1.0))
            for spacing, budget in trials:
                path, _ = plan(grid, pose, GatePassage(gate, grid, radii), radii=radii,
                               step_mm=spacing, max_nodes=3200, heuristic_weight=1.65, first_step=first_step,
                               clearance_cost=cost, deadline=min(deadline, time.monotonic() + budget),
                               checkpoints=() if next_gate_only else gates[first_gate:last + 1])
                if path and live_path_clear(points, pose, path, radii) and time.monotonic() < deadline:
                    entry = path[-1].end
                    target = Waypoint(entry.x, entry.y, entry.yaw, radius=26)
                    corner = bool(abs(yaw_delta(entry.yaw, pose.yaw)) > math.pi/4)
                    return CourseWindow(pose, first_gate, last + 1, target, corner, tuple(path))
    target, corner, path = plan_course_gate(grid, pose, gates, first_gate, radii, points, deadline=deadline)
    observed = map_points(points, pose)
    next_gate = first_gate + 1
    limited_by = ""
    for index in range(next_gate, min(len(gates), first_gate + gate_count)):
        if time.monotonic() >= deadline:
            limited_by = "The route planning deadline expired"
            break
        end = path[-1].end
        try:
            next_target, turning, suffix = plan_course_gate(grid, end, gates, index, radii, lidar_points(observed, end),
                                                           deadline=deadline)
        except TrialBlocked as error:
            limited_by = str(error)
            break
        target, corner = next_target, corner or turning
        path.extend(suffix)
        next_gate = index + 1
    return CourseWindow(pose, first_gate, next_gate, target, corner, tuple(path), limited_by)


class CourseContinuation:
    def __init__(self, planner, grid: Map, gates: tuple[CourseGate, ...], radii, window: CourseWindow,
                 deadline: float, on_append=None, on_event=None):
        self.planner, self.grid, self.gates, self.radii = planner, grid, gates, radii
        self.window, self.deadline, self.on_append = window, deadline, on_append
        self.on_event = on_event
        self.future = None
        self.unavailable = False
        self.retried = False

    def prefetch(self, pose: Pose, points: np.ndarray) -> None:
        end, index = self.window.path[-1].end, self.window.next_gate
        try:
            self.requested_at = time.monotonic()
            # Include queue time. A superseded request must release the planner before the lap ends.
            expires = min(self.deadline, self.requested_at + COURSE_PLAN_WINDOW_S)
            tail_points = lidar_points(map_points(points, pose), end)
            self.future = self.planner.submit(plan_course_window, self.grid, end, self.gates, index, self.radii,
                                              tail_points, expires, gate_count=CONTINUATION_GATES)
            if self.on_event is not None:
                record_plan(self.on_event, source="rolling", grid=self.grid, start=end, gates=self.gates, index=index,
                            radii=self.radii, points=tail_points, deadline=expires, gate_count=CONTINUATION_GATES,
                            submitted_ns=round(self.requested_at * 1_000_000_000))
        except BrokenProcessPool as error:
            self.unavailable = True
            record("course_continuation_unavailable", next_gate=index, reason=str(error))

    def __call__(self, pose: Pose, points: np.ndarray):
        if self.unavailable or time.monotonic() >= self.deadline:
            return None
        if self.future is None:
            self.prefetch(pose, points)
        if self.future is None or not self.future.done():
            return None
        future, self.future = self.future, None
        try:
            result = future.result()
        except (TrialBlocked, BrokenProcessPool) as error:
            if self.on_event is not None:
                self.on_event("planning_result", source="rolling", gate=self.window.next_gate,
                              submitted_ns=round(self.requested_at * 1_000_000_000), reason=str(error))
            end = self.window.path[-1].end
            if (isinstance(error, TrialBlocked) and not self.retried
                    and math.hypot(end.x - pose.x, end.y - pose.y) >= 500):
                self.retried = True
                record("course_continuation_retry", next_gate=self.window.next_gate, reason=str(error))
                return None
            self.unavailable = True
            record("course_continuation_unavailable", next_gate=self.window.next_gate, reason=str(error))
            return None
        if (result.start != self.window.path[-1].end or result.first_gate != self.window.next_gate
                or not result.first_gate < result.next_gate <= len(self.gates) or not result.path):
            raise TrialBlocked("The route continuation does not join the verified endpoint")
        self.window = result
        self.retried = False
        if self.on_event is not None:
            self.on_event("planning_result", source="rolling", gate=result.first_gate, through_gate=result.next_gate,
                          submitted_ns=round(self.requested_at * 1_000_000_000), reason=result.limited_by or None)
        record("course_continuation", from_gate=result.first_gate, through_gate=result.next_gate,
               latency_ms=round((time.monotonic()-self.requested_at)*1000), limited_by=result.limited_by)
        if self.on_append is not None:
            self.on_append(result.start, result.path)
        return result.target, result.path, result.next_gate == len(self.gates)

    def close(self) -> None:
        if self.future is not None:
            self.future.cancel()


def get_plan(grid: Map, start: Pose, lap: Lap, radii, points: np.ndarray | None = None):
    if points is not None:
        grid = live_planning_grid(grid, start, points)

    @cache
    def first_step(travel, steer):
        return points is None or forward_sweep(grid, start, radii, points, travel, steer)

    candidates = list(lap.candidates(start, radii))
    for goal, corner in candidates:
        if corner:
            if result := corner_arc(grid, start, goal, lap.direction, radii, first_step):
                return result
    for corner in (True, False):
        goals = tuple(goal for goal, turning in candidates if turning == corner and goal.has_clear_pose(grid))
        if not goals:
            continue
        tiers = {}
        if not corner and points is not None:
            a, b = math.cos(lap.heading), math.sin(lap.heading)
            for goal in goals:
                ahead = round(a * (goal.x-start.x) + b * (goal.y-start.y))
                if ahead >= 350:
                    tiers.setdefault(ahead, []).append(goal)
        groups = [(tuple(tiers[ahead]), True) for ahead in sorted(tiers, reverse=True)]
        groups.append((goals, False))
        cost = clearance_cost(grid) if tiers else None
        for targets, extended in groups:
            if not corner and points is not None:
                for goal in targets:
                    if progress := straight_progress(grid, start, goal, radii, points):
                        return goal, False, [progress]
            group = WaypointGroup(targets)
            for step in (75, 54):
                path, _ = plan(grid, start, group, step_mm=step, radii=radii, max_nodes=2000 if extended else 7900,
                               heuristic_weight=1.85, first_step=first_step, clearance_cost=cost if extended else None)
                if path and (not extended or live_path_clear(points, start, path, radii)):
                    goal = min((item for item in targets if item.reached(path[-1].end)),
                               key=lambda item: item.distance(path[-1].end))
                    return goal, corner, path
    raise TrialBlocked("No forward path from the current mapped pose")


def reverse_plan(grid: Map, start: Pose, lap: Lap, radii, points: np.ndarray):
    if not (points[:, 0] < -AXLE_TO_LIDAR).any():
        raise TrialBlocked("A reverse path requires live rear clearance")
    reference = Waypoint(start.x, start.y, start.yaw)
    mapped = map_points(points, start) if lap.route is not None else None
    for distance in (55, 75, REVERSE_DISTANCE_MM - REVERSE_BRAKE_MM):
        for steer in (0, .32, -.32, .65, -.65, 1, -1):
            end = move(start, -distance, steer, REVERSE_RADII)
            reverse = Primitive(end, -distance, steer)
            try:
                check_reverse_sweep(grid, start, reference, reverse, points, REVERSE_BRAKE_MM, margin=LIVE_CLEARANCE_MM)
                if lap.route is None:
                    target, corner, track = get_plan(grid, end, lap, radii)
                else:
                    target, corner, track = plan_saved_course(grid, end, lap.route, radii, lidar_points(mapped, end),
                                                              max_nodes=3500)
                verify_reverse_exit(grid, start, target, reverse, radii, brake_mm=REVERSE_BRAKE_MM)
            except TrialBlocked:
                continue
            return target, corner, [reverse, *track]
    raise TrialBlocked("No reverse maneuver with a checked stopping distance and forward exit")


def clearance_arc(grid: Map, recovery: Map, start: Pose, lap: Lap, radii, points: np.ndarray):
    models = [tuple(radius*scale for radius in radii) for scale in (.9, 1, 1.12)]
    for distance in (55, 75, 100, 105, 150, 175, 200, 205):
        for steer in (0, -.32, .32, -.45, .45, -.65, .65, -1, 1):
            end = move(start, distance, steer, radii)
            radius = min(28, distance / 4)
            goal = Waypoint(end.x, end.y, end.yaw, radius=radius)
            if not all(grid.clear(move(start, distance+shift, steer, model))
                       for model in models for shift in (-radius, 0, 15)):
                continue
            if not all(recovery.arc_clear(start, distance+15, steer, goal, model)
                       and live_arc_clear(points, distance+15, steer, model, margin=LIVE_CLEARANCE_MM)
                       for model in models):
                continue
            outer = lap.outer
            try:
                get_plan(grid, end, lap, radii)
            except TrialBlocked:
                continue
            finally:
                lap.outer = outer
            return goal, [Primitive(end, distance, steer)]
    return None


def clearance_exit(grid: Map, recovery: Map, start: Pose, lap: Lap, radii, points: np.ndarray):
    if not live_arc_clear(points, 0, 0, radii, margin=LIVE_CLEARANCE_MM):
        raise TrialBlocked("Live LiDAR blocks the parked footprint")
    if not recovery.clear(start):
        raise TrialBlocked("The map blocks the parked footprint")
    if direct := clearance_arc(grid, recovery, start, lap, radii, points):
        return direct

    # Drive past a close obstacle beside the rear before swinging the tail away.
    # Replan after stopping. Every tested stop must have a checked route out.
    for lead, tolerance in ((55, 13.75), (48, 10), (75, 18.75)):
        end = move(start, lead, 0, radii)
        goal = Waypoint(end.x, end.y, end.yaw, radius=tolerance)
        if (not recovery.arc_clear(start, lead + 15, 0, goal, radii)
                or not live_arc_clear(points, lead + 15, 0, radii, margin=LIVE_CLEARANCE_MM)):
            continue
        if all(clearance_arc(grid, recovery, move(start, travel, 0, radii), lap, radii,
                             points - (travel, 0))
               for travel in np.linspace(lead - goal.radius, lead + 15, 7)):
            return goal, [Primitive(end, lead, 0)]
    raise TrialBlocked("No swept path can leave the clearance margin")


def keep_lidar_running(stop: Event) -> None:
    while not stop.wait(1.0):
        try:
            fetch_scan()
        except OSError:
            pass


def update_parked_map(runner: FieldRun, evidence: CourseEvidence, lap: Lap, preview: MapPreview, extra: int,
                      *, integrate: bool = True):
    points, state = runner.settle(require_clear=False)
    parked = runner.pose, state["count"]
    observations = [points]
    for _ in range(extra):
        result = runner.next_scan(time.monotonic() + .18, require_clear=False, parked_reference=parked)
        if result is None or not stationary(result[1]) or result[1]["count"] != state["count"]:
            raise TrialBlocked("Map localization could not settle at the waypoint")
        observations.append(result[0])
    runner.pose = parked[0]
    if integrate:
        evidence.observe(runner.pose, observations)
        runner.grid = evidence.grid()
        runner.registration = Registration(runner.grid)
        preview.update_grid(evidence)
    lap.update_walls(runner.pose, runner.scan["course"])
    lap.note_corner(runner.pose, runner.scan["course"])
    return np.vstack(observations), state, runner.grid


def refresh_saved_clearance(runner: FieldRun, evidence: CourseEvidence, state: dict, deadline: float):
    pose = runner.pose
    parked = pose, state["count"]
    candidate = CourseEvidence(evidence.values.copy(), evidence.origin)
    try:
        # Seven independent updates can move saturated occupied evidence below zero.
        for _ in range(7):
            observations = []
            for _ in range(4):
                result = runner.next_scan(min(deadline, time.monotonic() + .18), require_clear=False,
                                          parked_reference=parked)
                if result is None:
                    raise TrialBlocked("LiDAR expired while confirming the parked clearance")
                points, state, _ = result
                match = runner.pose
                if (not stationary(state) or state["count"] != parked[1]
                        or math.hypot(match.x-pose.x, match.y-pose.y) > 15
                        or abs(yaw_delta(match.yaw, pose.yaw)) > math.radians(2.5)):
                    raise TrialBlocked("The vehicle did not stay parked while confirming clearance")
                if not live_arc_clear(points, 0, 0, runner.radii, margin=LIVE_CLEARANCE_MM):
                    raise TrialBlocked("Live LiDAR blocks the parked footprint")
                observations.append(points)
            candidate.observe(pose, observations)
            grid = candidate.grid()
            if grid.clear(pose):
                registration = Registration(grid)
                evidence.values = candidate.values
                runner.grid, runner.registration = grid, registration
                return np.vstack(observations), state, grid
    finally:
        runner.pose = pose
    return None


def run(args: argparse.Namespace, benchmark: CourseBenchmark | None = None) -> int:
    from a733_chassis_ws import DEFAULT_CONFIG, daemon_request, reply_json

    before = json.loads(reply_json(daemon_request("state")))
    if not stationary(before):
        raise TrialBlocked("The chassis must be parked to begin LiDAR navigation")
    scan, samples = acquire()
    after = json.loads(reply_json(daemon_request("state")))
    if not stationary(after) or after["count"] != before["count"]:
        raise TrialBlocked("The vehicle moved during map registration")
    direction = 1 if args.direction == "ccw" else -1
    right = scan["course"]["right" if direction>0 else "left"]
    seed = Pose(-AXLE_TO_LIDAR, 0, 0)
    loaded = args.map.is_file()
    route_reference, route_index = None, 0
    if loaded:
        with np.load(args.map, allow_pickle=False) as data:
            if int(data["resolution_mm"]) != CELL_MM or int(data["direction"]) != direction:
                raise TrialBlocked("The saved map uses different navigation settings")
            evidence = CourseEvidence(data["evidence"], data["origin"])
            seed = Pose(*map(float, data["pose"]))
            lap = Lap(Pose(*map(float, data["initial"])), float(data["axis"]), direction)
            lap.trace = data["trace"].tolist()
            lap.turns = int(data["turns"])
            if "reverse_seconds" in data:
                lap.reverse_seconds = float(data["reverse_seconds"])
            elif "reversed" in data and bool(data["reversed"]):
                lap.reverse_seconds = REVERSE_LAP_SECONDS
            if "walls" in data:
                lap.walls = data["walls"].tolist()
            if "route_reference" in data:
                route_reference = data["route_reference"]
                route_index = 0 if args.new_lap else int(data["route_gate"])
            elif args.new_lap and "status" in data and str(data["status"]) == "lap_completed":
                route_reference = data["trace"]
    else:
        if right is None:
            raise TrialBlocked("No long outer wall at the initial pose")
        lap = Lap(seed, math.radians(right["heading_deg"]), direction)
        evidence = CourseEvidence()
        evidence.observe(seed, samples)
    grid = evidence.grid()
    preview = MapPreview(evidence, lap)
    timing_from_start = args.new_lap or (lap.turns == 0 and route_index == 0 and len(lap.trace) == 1)

    def on_pose(pose: Pose) -> None:
        lap.add(pose)
        if preview.started_at is not None:
            preview.publish(pose)

    emit = benchmark.emit if benchmark is not None else None
    segmented = benchmark is not None and benchmark.metadata["mode"] == "segmented"
    runner = FieldRun(grid, Waypoint(seed.x, seed.y, seed.yaw), on_pose=on_pose,
                      on_state=preview.sample_chassis if args.execute else None, on_event=emit)
    calibration = None
    calibration_path = args.speed_calibration or DEFAULT_CALIBRATION
    if not segmented and (args.speed_calibration is not None or calibration_path.is_file()):
        if benchmark is not None:
            data = calibration_path.read_bytes()
            calibration_path = benchmark.directory / "speed-calibration.json"
            calibration_path.write_bytes(data)
            benchmark.metadata["speed_calibration_sha256"] = sha256(data).hexdigest()
        try:
            calibration = SpeedCalibration.load(calibration_path, DEFAULT_CONFIG, runner.max_rate)
        except ValueError as error:
            raise TrialBlocked(str(error)) from error
        record("speed_calibration", targets=[band.target for band in calibration.bands])
    runner.count, runner.pose = after["count"], seed
    points, state = runner.settle(initial=True, require_clear=False)
    if state["count"] != after["count"]:
        raise TrialBlocked("The vehicle moved before map registration settled")
    points = np.vstack([*samples[-3:], points])
    lap.update_walls(runner.pose, scan["course"] if not loaded else runner.scan["course"])
    route = None
    if route_reference is not None:
        try:
            route = CourseRoute(route_reference, lap.home, direction, route_index)
        except ValueError as error:
            raise TrialBlocked(str(error)) from error
    if benchmark is not None:
        if route is None:
            raise TrialBlocked("A LiDAR benchmark needs a saved complete course")
        if not route.at_start(runner.pose):
            raise TrialBlocked("The parked chassis is outside the saved lap start zone")
        course_hash = sha256(np.asarray(route.reference, dtype="<f8").tobytes())
        course_hash.update(np.asarray([route.home.x, route.home.y, route.home.yaw, direction], dtype="<f8").tobytes())
        map_hash = sha256(evidence.values.tobytes())
        map_hash.update(np.asarray([*evidence.values.shape, *evidence.origin, CELL_MM], dtype="<i8").tobytes())
        finish = route.gates[-1].pose
        benchmark.metadata.update(course_sha256=course_hash.hexdigest(), map_evidence_sha256=map_hash.hexdigest(),
                                  chassis_sha256=sha256(DEFAULT_CONFIG.read_bytes()).hexdigest(),
                                  speed_targets_cnt_s=[band.target for band in calibration.bands] if calibration else [FORWARD_RATE],
                                  start_pose=[runner.pose.x, runner.pose.y, runner.pose.yaw],
                                  finish_line=[finish.x, finish.y, finish.yaw])
        preview.benchmark = {"run_id": benchmark.directory.name, "mode": benchmark.metadata["mode"]}
    if args.new_lap:
        wall = runner.scan["course"]["right" if direction > 0 else "left"]
        if wall is not None and abs(wall["heading_deg"]) <= 20:
            axis = runner.pose.yaw + math.radians(wall["heading_deg"])
        elif route is not None:
            axis = runner.pose.yaw
        elif loaded and abs(yaw_delta(runner.pose.yaw, lap.heading)) <= math.radians(20):
            axis = lap.heading
        else:
            raise TrialBlocked("Start a new lap from a parked pose aligned with the outer wall")
        prior_walls = lap.walls
        lap = Lap(route.home if route is not None else runner.pose, axis, direction)
        lap.trace = [[runner.pose.x, runner.pose.y, runner.pose.yaw]]
        lap.walls = prior_walls
        preview.lap = lap
    else:
        lap.note_corner(runner.pose, runner.scan["course"])
        if route is not None and route.advance(runner.pose):
            record("course_gate", index=route.index, total=len(route.gates), count=state["count"])
    lap.route = route

    finish_crossed = False

    def record_gate(pose, chassis) -> bool:
        nonlocal finish_crossed
        if route.advance(pose):
            record("course_gate", index=route.index, total=len(route.gates), count=chassis["count"])
            if emit is not None:
                emit("course_gate", index=route.index, total=len(route.gates), count=chassis["count"])
        if not finish_crossed and route.index == len(route.gates) and lap.done(pose):
            finish_crossed = True
            preview.crossed_lap()
            if emit is not None:
                emit("finish_confirmation", count=chassis["count"], pose=[pose.x, pose.y, pose.yaw])
        return finish_crossed

    if loaded:
        evidence.observe(runner.pose, samples)
        grid = evidence.grid()
        runner.grid, runner.registration = grid, Registration(grid)
        preview.update_grid(evidence)
    status = "parked"
    scanner_stop = Event()
    scanner = None
    if args.execute:
        runner.lock()
        at_home = route.at_start(runner.pose) if route is not None else math.hypot(runner.pose.x - lap.home.x, runner.pose.y - lap.home.y) <= 25
        preview.start_run(state, whole_lap=timing_from_start and at_home)
        preview.status = "planning"
        preview.publish(runner.pose)
        scanner = Thread(target=keep_lidar_running, args=(scanner_stop,), daemon=True)
        scanner.start()
    end = time.monotonic() + args.seconds
    planner = None
    active_count = None
    terminal_stop = None
    try:
        if args.execute and route is not None and not segmented:
            planner = ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn"))
        failures = 0
        pending = None
        for index in count():
            if time.monotonic() >= end:
                raise TrialBlocked("The recorded lap reached its time limit")
            if finish_crossed or lap.done(runner.pose):
                status = "lap_completed"
                lap.turns = max(4, lap.turns)
                preview.crossed_lap()
                record("lap_completed", turns=lap.turns, pose=[runner.pose.x, runner.pose.y, runner.pose.yaw])
                return 0
            if route is not None and route.index == len(route.gates):
                raise TrialBlocked("The saved course ended before the start-line crossing could be verified")
            if args.execute:
                preview.status = "planning"
                preview.next_publish = 0.0
                preview.publish(runner.pose)
            if (route is not None and not grid.clear(runner.pose)
                    and live_arc_clear(points, 0, 0, runner.radii, margin=LIVE_CLEARANCE_MM)):
                if refreshed := refresh_saved_clearance(runner, evidence, state, end):
                    points, state, grid = refreshed
                    preview.update_grid(evidence)
                    record("parked_map_refreshed", count=state["count"])
            reverse_time = min(REVERSE_COMMAND_S, REVERSE_LAP_SECONDS - lap.reverse_seconds - .03)
            recovering = False
            window = None
            for attempt in range(3):
                route_error = "The saved map blocks the parked footprint"
                if grid.clear(runner.pose):
                    planning_started = time.monotonic_ns()
                    try:
                        if pending is None:
                            if route is None:
                                departure = get_plan(grid, runner.pose, lap, runner.radii, points)
                            else:
                                gate_count = 1 if segmented else STARTING_GATES
                                if emit is not None:
                                    record_plan(emit, source="parked", grid=grid, start=runner.pose, gates=route.gates,
                                                index=route.index, radii=runner.radii, points=points, deadline=end,
                                                gate_count=gate_count, submitted_ns=planning_started)
                                window = plan_course_window(grid, runner.pose, route.gates, route.index, runner.radii,
                                                            points, end, gate_count=gate_count)
                                if window.limited_by:
                                    record("course_window_limited", through_gate=window.next_gate, reason=window.limited_by)
                                departure = window.target, window.corner, window.path
                        else:
                            target, corner = pending
                            exit_path = choose_path(grid, runner.pose, target, 0, runner.radii)
                            first = exit_path[0]
                            if not forward_sweep(grid, runner.pose, runner.radii, points, first.travel, first.steer):
                                raise TrialBlocked("Live LiDAR blocks the planned reverse exit")
                            departure = target, corner, exit_path
                    except TrialBlocked as error:
                        if emit is not None:
                            emit("planning_result", source="parked", gate=route.index,
                                 submitted_ns=planning_started, reason=str(error))
                        route_error = str(error)
                        pending = None
                    else:
                        if emit is not None:
                            emit("planning_result", source="parked", gate=route.index,
                                 submitted_ns=planning_started, reason=None)
                        target, corner, path = departure
                        break
                if route is not None:
                    if attempt == 2:
                        if (args.allow_reverse and reverse_time >= .22 and grid.clear(runner.pose)
                                and live_arc_clear(points, 0, 0, runner.radii, margin=LIVE_CLEARANCE_MM)):
                            target, corner, path = reverse_plan(grid, runner.pose, lap, runner.radii, points)
                            break
                        raise TrialBlocked(route_error)
                    record("clearance_recheck", reason=route_error)
                    points, state, grid = update_parked_map(runner, evidence, lap, preview, extra=3, integrate=attempt == 0)
                    continue
                # Use the live margin in millimetres with the unexpanded footprint grid.
                recovery_grid = evidence.grid(margin=0)
                try:
                    target, path = clearance_exit(grid, recovery_grid, runner.pose, lap, runner.radii, points)
                except TrialBlocked as error:
                    if attempt == 2:
                        if (not args.allow_reverse or reverse_time < .22 or not grid.clear(runner.pose)
                                or not live_arc_clear(points, 0, 0, runner.radii, margin=LIVE_CLEARANCE_MM)):
                            raise
                        target, corner, path = reverse_plan(grid, runner.pose, lap, runner.radii, points)
                        break
                    record("clearance_recheck", reason=str(error))
                    points, state, grid = update_parked_map(runner, evidence, lap, preview, extra=3, integrate=attempt == 0)
                else:
                    recovering = True
                    runner.grid = recovery_grid
                    corner = False
                    record("clearance_recovery", distance=path[0].travel, steering=path[0].steer)
                    break
            pending = None
            runner.passage = target
            record("waypoint", count=state["count"], x=round(target.x), y=round(target.y),
                   heading=round(math.degrees(target.yaw)), corner=corner, steps=len(path), index=index)
            if not args.execute:
                return 0
            preview.status = "running"
            preview.set_path(runner.pose, path, runner.radii)
            preview.publish(runner.pose)
            if index == 0:
                now = runner.state()
                if not stationary(now) or now["count"] != state["count"]:
                    raise TrialBlocked("The vehicle moved before the first waypoint")
            previous_count = state["count"]
            active_count = previous_count
            reversing = path[0].travel < 0
            stop_kind, stop_reason = ("reverse" if reversing else "waypoint"), None
            continuation = None
            try:
                if reversing:
                    spent = lap.reverse_seconds

                    def reserve_reverse_time():
                        lap.reverse_seconds = spent + reverse_time + .03
                        evidence.save(args.map, lap, runner.pose, status)

                    elapsed, stop_reason = runner.reverse(path[0], brake_mm=REVERSE_BRAKE_MM, max_seconds=reverse_time,
                                                          margin=LIVE_CLEARANCE_MM, before_drive=reserve_reverse_time)
                    lap.reverse_seconds = spent + elapsed
                    if stop_reason is not None:
                        stop_kind = "replan"
                    elif route is None:
                        pending = target, corner
                else:
                    if window is not None and planner is not None and window.next_gate < len(route.gates):
                        continuation = CourseContinuation(
                            planner, grid, route.gates, runner.radii, window, end,
                            on_append=lambda pose, steps: preview.set_path(pose, steps, runner.radii, append=True), on_event=emit)
                        continuation.prefetch(runner.pose, points)
                    stop_reason = runner.follow(path, fixed_steering=recovering, deadline=end if route is not None else None,
                                                on_progress=record_gate if route is not None else None, continuation=continuation,
                                                speed_calibration=calibration if route is not None else None)
            except TrialBlocked as error:
                stop_kind, stop_reason = "replan", str(error)
                record("replan", reason=stop_reason)
            finally:
                if continuation is not None:
                    continuation.close()
            # A valid parked pose can touch the old map's clearance margin. Rebuild the grid
            # from fresh observations before testing any new motion, never while driving.
            points, state, grid = update_parked_map(runner, evidence, lap, preview, extra=3)
            if route is not None:
                record_gate(runner.pose, state)
            advance = previous_count - state["count"] if reversing else state["count"] - previous_count
            active_count = None
            if stop_kind == "waypoint" and (finish_crossed or lap.done(runner.pose)):
                stop_kind = "finish"
            if advance >= 12 or stop_reason is not None:
                preview.note_stop(stop_kind, stop_reason, moved=advance >= 12)
                if emit is not None:
                    emit("stop", kind=stop_kind, reason=stop_reason, moved=advance >= 12)
            if advance < 12:
                failures += 1
                if failures >= 2:
                    raise TrialBlocked("The planned motion is blocked by the current LiDAR view")
            else:
                failures = 0
            evidence.save(args.map, lap, runner.pose, status)
            preview.publish(runner.pose, checkpoint=True)
    except (TrialBlocked, OSError, KeyboardInterrupt) as error:
        if isinstance(error, KeyboardInterrupt):
            terminal_stop = "interrupted", None
        else:
            status = "blocked"
            terminal_stop = "blocked", str(error)
        raise
    finally:
        scanner_stop.set()
        try:
            if scanner is not None:
                scanner.join(timeout=.25)
            if args.execute:
                runner.release()
                stopped = runner.state()
                until = time.monotonic() + 1.5
                while not stationary(stopped) and time.monotonic() < until:
                    time.sleep(.045)
                    stopped = runner.state()
                parked = stationary(stopped)
                record("final_state", parked=parked, count=stopped["count"])
                preview.sample_chassis(stopped, force=True)
                if not parked:
                    status = "blocked"
                    terminal_stop = "blocked", "Chassis did not come to a confirmed stop"
                if terminal_stop is not None:
                    moved = active_count is not None and abs(stopped["count"] - active_count) >= 12
                    preview.note_stop(*terminal_stop, moved=parked and moved)
                preview.finish_run(completed=status == "lap_completed")
                if emit is not None and parked:
                    emit("parked", count=stopped["count"], chassis=stopped)
            if args.execute or not loaded:
                evidence.save(args.map, lap, runner.pose, status)
                preview.status = status
                if args.execute and benchmark is not None:
                    result = benchmark.finish(status, parked=parked, count=stopped["count"],
                                              gates=[route.index, len(route.gates)], stops=preview.stop_counts,
                                              reason=None if terminal_stop is None else terminal_stop[1],
                                              saved_map_sha256=sha256(args.map.read_bytes()).hexdigest())
                    preview.benchmark.update(metrics=result["metrics"], recording_complete=result["recording_complete"],
                                             first_command_to_finish_confirmation_ms=result["first_command_to_finish_confirmation_ms"])
                preview.publish(runner.pose, checkpoint=True)
            if args.execute and not parked:
                raise TrialBlocked("Chassis did not come to a confirmed stop")
        finally:
            if planner is not None:
                planner.shutdown(wait=False, cancel_futures=True)


def main() -> int:
    import fcntl

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True, type=Path, help="Load or save the reusable course map")
    parser.add_argument("--direction", choices=("ccw","cw"), default="ccw")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--allow-reverse", action="store_true", help="Allow up to one second per lap when rear clearance is observed")
    parser.add_argument("--new-lap", action="store_true", help="Reuse the map and start a lap at the current parked pose")
    parser.add_argument("--speed-calibration", type=Path, help="Measured braking and turning limits for this chassis")
    parser.add_argument("--benchmark", choices=MODES, help="Time a new lap and archive its inputs, actions, and results")
    parser.add_argument("--benchmark-directory", type=Path, default=BENCHMARK_DIRECTORY)
    parser.add_argument("--seconds", type=int, choices=range(15,241), default=180, metavar="15–240")
    args = parser.parse_args()
    if args.benchmark == "segmented" and args.speed_calibration is not None:
        parser.error("The segmented benchmark uses a fixed 530 cnt/s target")
    with Path("/run/pi-tractor-lidar-navigation.lock").open("w", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise TrialBlocked("Another LiDAR navigation process has the map open") from error
        if args.benchmark is None:
            return run(args)
        benchmark = CourseBenchmark(args.benchmark_directory, args.map, args.benchmark, execute=args.execute)
        record("benchmark", directory=str(benchmark.directory), mode=args.benchmark)
        args.map, args.new_lap = benchmark.map, True
        try:
            code = run(args, benchmark)
        except KeyboardInterrupt:
            benchmark.finish("interrupted")
            raise
        except (TrialBlocked, OSError, ValueError) as error:
            benchmark.finish("blocked", reason=str(error))
            raise
        else:
            benchmark.finish("verified_departure")
            return code


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (TrialBlocked, OSError) as exc:
        record("blocked", reason=str(exc))
        raise SystemExit(1)
    except KeyboardInterrupt:
        record("interrupted")
        raise SystemExit(130)
