"""Registered point-cloud map and collision-checked Ackermann path search."""

from dataclasses import dataclass
from functools import cached_property, lru_cache
from heapq import heappop, heappush
from itertools import count, product
import math
from pathlib import Path
import time
from typing import Callable, Protocol

import cv2
import numpy as np

CELL_MM = 20
AXLE_TO_LIDAR = 95
BODY_MM = (-100, 200, 130)  # Rear boundary, nose and half width, relative to the rear axle.
ANGLE_STEPS = 72
ARC_SAMPLE_MM = 12
TURN_RADII = (345, 240)
REVERSE_RADII = (345, 215)


def yaw_delta(current: float, reference: float) -> float:
    return (current - reference + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def project(self, x: float, y: float) -> tuple[float, float]:
        a, b = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + a*x - b*y, self.y + b*x + a*y

    def lidar(self) -> tuple[float, float, float]:
        return *self.project(AXLE_TO_LIDAR, 0), self.yaw


class LapLine:
    def __init__(self, path: Path):
        try:
            with np.load(path, allow_pickle=False) as data:
                stations, x, y, yaw, bends = (np.asarray(data[name], dtype=float) for name in
                                              ("s_m", "x_m", "y_m", "yaw_rad", "curvature_m_inv"))
                length = float(data["lap_length_m"].item())
                parking = np.asarray(data["parking_pose_mm"], dtype=float) if "parking_pose_mm" in data else None
        except KeyError as error:
            raise ValueError("The fitted lap line is missing samples") from error
        if (stations.ndim != 1 or stations.size < 3 or
                any(values.shape != stations.shape for values in (x, y, yaw, bends)) or
                not np.isfinite(np.stack((stations, x, y, yaw, bends))).all() or not math.isfinite(length)):
            raise ValueError("Invalid lap line samples")
        steps = np.diff(np.r_[stations, length]) * 1000
        self.xy = np.column_stack((x, y)) * 1000
        distances = np.linalg.norm(np.diff(np.vstack((self.xy, self.xy[:1])), axis=0), axis=1)
        winding = float(np.sum(np.diff(np.unwrap(np.r_[yaw, yaw[0]]))))
        if (stations[0] != 0 or np.any((steps <= 0) | (steps > CELL_MM)) or np.any(distances > CELL_MM)
                or not math.isclose(abs(winding), math.tau)):
            raise ValueError("The lap line must be a densely sampled closed loop")
        self.start = Pose(*self.xy[0], yaw[0])
        if parking is not None and (parking.shape != (3,) or not np.isfinite(parking).all()):
            raise ValueError("Invalid parking pose for the lap line")
        self.parking = self.start if parking is None else Pose(*parking)
        self.direction = 1 if winding > 0 else -1
        self.stations, self.yaw, self.length = stations * 1000, yaw, length * 1000
        self.bends = bends / 1000
        self.preview_stations = np.r_[self.stations, self.stations + self.length].tolist()
        self.preview_curvatures = np.abs(np.r_[self.bends, self.bends]).tolist()

    def peak_steering(self, radii: tuple[float, float]) -> float:
        return float(np.max(np.where(self.bends > 0, self.bends * radii[0], -self.bends * radii[1])))

    def clears(self, grid: "Map") -> bool:
        return all(grid.clear(Pose(*point, yaw)) for point, yaw in zip(self.xy, self.yaw))

    def track(self, pose: Pose, radii: tuple[float, float]) -> tuple[float, float, float, int]:
        relative = self.xy - (pose.x, pose.y)
        angle = (self.yaw - pose.yaw + math.pi) % math.tau - math.pi
        nearest = int(np.argmin((relative**2).sum(axis=1) + (100 * angle)**2))
        ahead = int(np.searchsorted(self.stations, (self.stations[nearest] + 320) % self.length)) % len(self.xy)
        dx, dy = relative[ahead]
        distance_squared = float(dx*dx + dy*dy)
        if distance_squared == 0:
            raise ValueError("The lap line has no point ahead of the chassis")
        bend = 2 * (math.cos(pose.yaw) * dy - math.sin(pose.yaw) * dx) / distance_squared
        steer = float(np.clip(-bend * radii[0 if bend > 0 else 1], -1, 1))
        return steer, float(np.linalg.norm(relative[nearest])), abs(float(angle[nearest])), nearest


def move(pose: Pose, travel_mm: float, steer: float, radii=TURN_RADII) -> Pose:
    if abs(steer) < 1e-9:
        return Pose(*pose.project(travel_mm, 0), pose.yaw)
    curvature = -steer / (radii[0] if steer < 0 else radii[1])
    theta = travel_mm * curvature
    x = math.sin(theta) / curvature
    y = 2 * math.sin(theta / 2) ** 2 / curvature
    return Pose(*pose.project(x, y), yaw_delta(pose.yaw + theta, 0))


@lru_cache(maxsize=128)
def arc_offsets(travel: float, steer: float, radii: tuple[float, float]) -> tuple[Pose, ...]:
    intervals = max(1, math.ceil(abs(travel) / ARC_SAMPLE_MM))
    origin = Pose(0, 0, 0)
    return tuple(move(origin, i * travel / intervals, steer, radii) for i in range(1, intervals + 1))


@dataclass(frozen=True)
class Primitive:
    end: Pose
    travel: float
    steer: float


class Goal(Protocol):
    def allows(self, pose: Pose) -> bool: ...
    def reached(self, pose: Pose) -> bool: ...
    def distance(self, pose: Pose) -> float: ...


@dataclass(frozen=True)
class ParkingSpot:
    pose: Pose
    radius_mm: float = 45

    def allows(self, pose: Pose) -> bool:
        return True

    def reached(self, pose: Pose) -> bool:
        return (math.hypot(pose.x - self.pose.x, pose.y - self.pose.y) <= self.radius_mm
                and abs(yaw_delta(pose.yaw, self.pose.yaw)) <= math.radians(14))

    def distance(self, pose: Pose) -> float:
        return (max(0, math.hypot(pose.x - self.pose.x, pose.y - self.pose.y) - self.radius_mm)
                + 110 * abs(yaw_delta(pose.yaw, self.pose.yaw)))


@dataclass(frozen=True)
class Passage:
    marker_x: float
    marker_y: float
    axis: float
    side: int
    # Lateral offset in millimetres between the cluster center and the LiDAR origin.
    crossing_offset: float = 115
    following_clearance: float = 55

    def coordinates(self, x: float, y: float) -> tuple[float, float]:
        c, s = math.cos(self.axis), math.sin(self.axis)
        return c * x + s * y, -s * x + c * y

    def relative(self, pose: Pose) -> tuple[float, float]:
        x, y, _ = pose.lidar()
        ahead, lateral = self.coordinates(x - self.marker_x, y - self.marker_y)
        return ahead, self.side * lateral

    def allows(self, pose: Pose) -> bool:
        ahead, lateral = self.relative(pose)
        return ahead < -55 or ahead > self.following_clearance or lateral >= self.crossing_offset

    def reached(self, pose: Pose) -> bool:
        ahead, lateral = self.relative(pose)
        return (ahead >= 280 and 145 <= lateral <= 325
                and abs(yaw_delta(pose.yaw, self.axis)) <= math.radians(24))

    def distance(self, pose: Pose) -> float:
        ahead, lateral = self.relative(pose)
        return (math.hypot(max(0, 350 - ahead), 220 - lateral)
                + 160 * abs(yaw_delta(pose.yaw, self.axis)))


class Map:
    def __init__(self, free: np.ndarray, occupied: np.ndarray, origin: tuple[float, float],
                 *, margin: float = 17, body=BODY_MM):
        if free.shape != occupied.shape or free.ndim != 2:
            raise ValueError("The occupancy and coverage arrays must share a map grid")
        self.origin = origin
        self.free = np.asarray(free, dtype=bool)
        self.occupied = np.asarray(occupied, dtype=bool)
        self.h, self.w = free.shape
        self.margin = margin
        self._unknown_or_occupied = np.ascontiguousarray(~(self.free & ~self.occupied), dtype=np.uint8)
        self.body = body
        rear, nose, half_width = body
        extent = math.ceil((max(abs(rear), nose) + half_width + 2 * margin) / CELL_MM)
        samples = np.arange(-extent, extent + 1, dtype=float) * CELL_MM
        self._footprint_samples = np.meshgrid(samples, samples)
        self._blocked: dict[int, np.ndarray] = {}

    def index(self, pose: Pose) -> tuple[int, int, int]:
        x = round((pose.x - self.origin[0]) / CELL_MM)
        y = round((pose.y - self.origin[1]) / CELL_MM)
        yaw = round(pose.yaw / math.tau * ANGLE_STEPS) % ANGLE_STEPS
        return x, y, yaw

    def clear(self, pose: Pose) -> bool:
        x, y, angle = self.index(pose)
        if not (0 <= x < self.w and 0 <= y < self.h):
            return False
        if angle not in self._blocked:
            rear, nose, half_width = self.body
            margin = self.margin
            gx, gy = self._footprint_samples
            yaw = angle * math.tau / ANGLE_STEPS
            a, b = math.cos(yaw), math.sin(yaw)
            along, across = a * gx + b * gy, -b * gx + a * gy
            kernel = ((rear - margin <= along) & (along <= nose + margin)
                      & (np.abs(across) <= half_width + margin)).astype(np.uint8)
            self._blocked[angle] = cv2.dilate(self._unknown_or_occupied, kernel,
                                              borderType=cv2.BORDER_CONSTANT, borderValue=1)
        return not self._blocked[angle][y, x]

    def arc_clear(self, pose: Pose, travel: float, steer: float, passage: Goal | None,
                  radii=TURN_RADII) -> bool:
        a, b = math.cos(pose.yaw), math.sin(pose.yaw)
        for offset in arc_offsets(travel, steer, tuple(radii)):
            sample = Pose(pose.x + a*offset.x - b*offset.y, pose.y + b*offset.x + a*offset.y,
                          yaw_delta(pose.yaw + offset.yaw, 0))
            if not self.clear(sample) or (passage is not None and not passage.allows(sample)):
                return False
        return True

    def surface_points(self) -> np.ndarray:
        iy, ix = self.occupied.nonzero()
        return np.ascontiguousarray(np.column_stack((ix, iy)) * CELL_MM + self.origin,
                                    dtype=np.float32)

    def with_obstacles(self, points: np.ndarray) -> "Map":
        """Overlay observed hits for this plan while preserving saved coverage."""
        x, y = np.rint((points - self.origin) / CELL_MM).astype(int).T
        valid = (0 <= x) & (x < self.w) & (0 <= y) & (y < self.h)
        x, y = x[valid], y[valid]
        if self.occupied[y, x].all():
            return self
        occupied = self.occupied.copy()
        occupied[y, x] = True
        return Map(self.free, occupied, self.origin, margin=self.margin, body=self.body)


def map_grid_payload(cells: np.ndarray, origin) -> dict:
    height, width = cells.shape
    flat = np.sign(cells).ravel()
    boundaries = np.r_[0, np.flatnonzero(flat[1:] != flat[:-1]) + 1, len(flat)]
    return {"origin": list(origin), "mm": CELL_MM, "width": width, "height": height,
            "runs": np.column_stack((flat[boundaries[:-1]], np.diff(boundaries))).ravel().tolist()}


def assemble(views, origin: tuple[float, float], shape: tuple[int, int]) -> tuple[np.ndarray, np.ndarray]:
    """Build free and hit masks from (LiDAR X, Y, yaw, body-relative hits) views."""
    free = np.zeros(shape, np.uint8)
    occupied = np.zeros(shape, np.uint8)
    for lx, ly, yaw, hits in views:
        a, b = math.cos(yaw), math.sin(yaw)
        world = hits @ np.array(((a, b), (-b, a))) + (lx, ly)
        start = tuple(np.rint((np.array((lx, ly)) - origin) / CELL_MM).astype(int))
        ends = np.rint((world - origin) / CELL_MM).astype(int)
        for end in ends:
            end_xy = tuple(end)
            cv2.line(free, start, end_xy, 1)
            cv2.circle(occupied, end_xy, 0, 1, -1)
    return cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)), occupied


def plan(grid: Map, start: Pose, passage: Goal, *, reverse_mm: int = 0,
         step_mm: int = 80, radii=TURN_RADII, reverse_radii=REVERSE_RADII,
         max_nodes: int = 16000, heuristic_weight: float = 1.18,
         first_step: Callable[[float, float], bool] | None = None,
         clearance_cost: np.ndarray | None = None, deadline: float = math.inf) -> tuple[list[Primitive], int]:
    """Search full swept routes. Only the first primitive may reverse."""
    if not grid.clear(start):
        return [], 0
    reverse_steps = [(-d, steer) for d in (55, 75, 85, 95, 105, 115, 125, 135)
                     if d <= reverse_mm for steer in (-1, -.65, 0, .65, 1)]
    forward_steps = [(d, steer) for d in (step_mm, max(24, step_mm - 12))
                     for steer in (0, -1, 1, -.65, .65, -.32, .32)]
    nodes, best, pending = [], {}, []
    sequence = count()
    def search_key(pose, reversed_):
        return round(pose.x / 8), round(pose.y / 8), grid.index(pose)[2], reversed_

    def push(pose, parent, action, cost, reversed_):
        key = search_key(pose, reversed_)
        if best.get(key, math.inf) <= cost:
            return
        best[key] = cost
        nodes.append((pose, parent, action, cost, reversed_))
        distance = passage.distance(pose)
        heappush(pending, (cost + heuristic_weight * distance, next(sequence), len(nodes)-1))

    push(start, -1, None, 0.0, False)
    expanded = 0
    while pending and expanded < max_nodes and time.monotonic() < deadline:
        _, _, node = heappop(pending)
        pose, parent, action, cost, reversed_ = nodes[node]
        if cost > best[search_key(pose, reversed_)]:
            continue
        expanded += 1
        if action is not None and passage.reached(pose):
            if time.monotonic() >= deadline:
                break
            path = []
            while action is not None:
                path.append(Primitive(pose, *action))
                pose, parent, action, _, _ = nodes[parent]
            return path[::-1], expanded
        for length, steer in forward_steps + (reverse_steps if parent < 0 else []):
            if parent < 0 and first_step is not None and not first_step(length, steer):
                continue
            model = reverse_radii if length < 0 else radii
            child = move(pose, length, steer, model)
            if not grid.clear(child) or not passage.allows(child):
                continue
            if not grid.arc_clear(pose, length, steer, passage, model):
                continue
            added = abs(length) * (1 + .15 * abs(steer)) + (45 if length < 0 else 0)
            if clearance_cost is not None:
                x, y, _ = grid.index(child)
                added += abs(length) * float(clearance_cost[y, x])
            push(child, node, (length, steer), cost + added, reversed_ or length < 0)
    return [], expanded


def scan_points(scan: dict, rate: float = 0, steer: float = 0, radii=TURN_RADII) -> np.ndarray:
    angles, distance = np.asarray(scan["points"], dtype=float).reshape(-1, 2).T
    forward_cd = scan["course"]["forward_deg"] * 100
    bearing = (angles - forward_cd + 18000) % 36000 - 18000
    valid = (distance > 0) & (np.abs(bearing) <= 9000)
    radians = np.deg2rad(bearing[valid] / 100)
    points = distance[valid, None] * np.column_stack((np.cos(radians), -np.sin(radians)))
    if rate and len(points):
        if "sweep_end_cd" in scan:
            # A front sector occupies part of the revolution. Use the original sweep endpoint for de-skew.
            phase = (scan["sweep_direction"] * (scan["sweep_end_cd"] - angles[valid])) % 36000 / 36000
            travel = -rate / scan["hz"] * phase
        else:
            travel = np.linspace(-rate / scan["hz"], 0, len(angles))[valid]
        x, y = points.T
        curvature = -steer / (radii[0] if steer < 0 else radii[1])
        if abs(curvature) < 1e-9:
            points[:, 0] += travel
        else:
            yaw = travel * curvature
            cosine, sine = np.cos(yaw), np.sin(yaw)
            moved_x = sine / curvature + AXLE_TO_LIDAR * (cosine - 1)
            moved_y = (1 - cosine) / curvature + AXLE_TO_LIDAR * sine
            points = np.column_stack((moved_x + cosine*x - sine*y, moved_y + sine*x + cosine*y))
    return points


@dataclass(frozen=True)
class _Match:
    pose: Pose
    error: float
    full_support: bool
    axes: np.ndarray | None = None


class Registration:
    _offsets = np.array(list(product((-50, -25, 0, 25, 50), (-50, -25, 0, 25, 50), (-8, -4, 0, 4, 8))))
    _offset_cost = .045 * np.linalg.norm(_offsets[:, :2], axis=1) + .17 * np.abs(_offsets[:, 2])
    _wall_shift = 32
    _wall_turn = math.radians(4)

    def __init__(self, grid: Map):
        self.grid = grid
        self.surface = grid.surface_points()
        if len(self.surface) < 80:
            raise ValueError("The map has too few registered returns")
        # FLANN_INDEX_KDTREE_SINGLE gives exact nearest neighbours for this small 2D map.
        self.tree = cv2.flann_Index(self.surface, {"algorithm": 4, "leaf_max_size": 12})
        self.full_support = False

    @cached_property
    def distance_to_wall(self) -> np.ndarray:
        return cv2.distanceTransform(np.uint8(~self.grid.occupied), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * CELL_MM

    @cached_property
    def wall_normals(self) -> tuple[np.ndarray, np.ndarray]:
        indices, distances = self.tree.knnSearch(self.surface, 8, params={"checks": 28})
        nearby = distances <= 65**2
        count = nearby.sum(axis=1)
        neighbors = self.surface[indices]
        center = (neighbors * nearby[:, :, None]).sum(axis=1) / count[:, None]
        offsets = (neighbors - center[:, None, :]) * nearby[:, :, None]
        values, axes = np.linalg.eigh(offsets.transpose(0, 2, 1) @ offsets / count[:, None, None])
        on_wall = (count >= 5) & (values[:, 1] >= 300) & (values[:, 0] <= .16 * values[:, 1])
        return axes[:, :, 0], on_wall

    def _has_wall_support(self, indices: np.ndarray, residuals: np.ndarray, lidar: np.ndarray) -> bool:
        # Give each occupied cell one vote regardless of ray density or viewing angle.
        best = np.full(len(self.surface), np.inf)
        np.minimum.at(best, indices, residuals)
        close = best <= 35**2
        if close.sum() < 36 or np.median(best[close]) > 14**2:
            return False
        directions, on_wall = self.wall_normals
        walls = close & on_wall
        normals = directions[walls]
        # A single wall or parallel walls cannot constrain motion along the corridor.
        if len(normals) < 27 or np.linalg.eigvalsh(normals.T @ normals)[0] < 4.5:
            return False
        lever = (self.surface[walls] - lidar) / 850
        jacobian = np.column_stack((normals, -normals[:, 0] * lever[:, 1] + normals[:, 1] * lever[:, 0]))
        singular = np.linalg.svd(jacobian, compute_uv=False)
        return bool(singular[-1] >= .10 * singular[0])

    def locate(self, points: np.ndarray, guess: Pose, *, constrain_motion: bool = False) -> tuple[Pose, float] | None:
        self.full_support = False
        ranges = np.linalg.norm(points, axis=1)
        # A moving vehicle can still match the nearby map when new distant returns enter the scan.
        for range_limit in (2600, 2100) if constrain_motion else (2600,):
            source = points[(ranges > 250) & (ranges < range_limit)][::2]
            if len(source) < 48:
                break
            for alignment in self._align(source, np.array([guess.lidar()])):
                if match := self._fit(source, guess, alignment, constrain_motion):
                    self.full_support = match.full_support and range_limit == 2600
                    return match.pose, match.error
        return None

    def _wall_heading_prior(self, guess: Pose, course: dict) -> Pose:
        left, right = course.get("left"), course.get("right")
        if left is None or right is None:
            return guess
        # Use the wall intercepts beside the LiDAR before an angular error grows with range.
        ranges = np.array((left["mm"], -right["mm"]))
        side = np.column_stack((-math.sin(guess.yaw)*ranges, math.cos(guess.yaw)*ranges))
        indices, squared = self._neighbors(side, np.array(guess.lidar()[:2]))
        normals, on_wall = self.wall_normals
        if not on_wall[indices].all() or (squared > 45**2).any():
            return guess
        nx, ny = normals[indices].T
        headings = np.arctan2(-nx, ny) - np.radians((left["heading_deg"], right["heading_deg"]))
        offsets = (headings - guess.yaw + math.pi/2) % math.pi - math.pi/2
        correction = float(offsets.mean())
        if (abs(offsets[0] - offsets[1]) <= self._wall_turn
                and self._wall_turn < abs(correction) <= math.radians(16)):
            return Pose(guess.x, guess.y, guess.yaw + correction)
        return guess

    def track_visible_walls(self, points: np.ndarray, guess: Pose, deadline: float = math.inf, *,
                            course: dict | None = None) -> tuple[Pose, float] | None:
        self.full_support = False
        if course is not None:
            guess = self._wall_heading_prior(guess, course)
        ranges = np.linalg.norm(points, axis=1)
        source = points[(ranges > 250) & (ranges < 2100)]
        if len(source) < 56:
            return None
        total = len(source)
        x, y, yaw = guess.lidar()
        a, b = math.cos(yaw), math.sin(yaw)
        indices, squared = self._neighbors(source @ ((a, b), (-b, a)), np.array((x, y)))
        source = source[self.wall_normals[1][indices] & (squared <= 42**2)]
        if len(source) < 56:
            return None
        for alignment in self._align(source, np.array([guess.lidar()]), deadline):
            match = self._fit(source, guess, alignment, True, verify_projection=True)
            if (match is not None and math.dist(match.pose.lidar()[:2], (x, y)) <= self._wall_shift
                    and abs(yaw_delta(match.pose.yaw, yaw)) <= self._wall_turn):
                self.full_support = match.full_support and len(source) >= .58 * total
                return match.pose, match.error
        return None

    def _align(self, source: np.ndarray, seeds: np.ndarray, deadline: float = math.inf):
        xy, yaw = seeds[:, :2], seeds[:, 2]
        valid = np.ones(len(seeds), dtype=bool)
        rank = .72 * (len(source) - 1)
        lower = int(rank)
        for _ in range(7):
            if time.monotonic() >= deadline or not valid.any():
                return
            a, b = np.cos(yaw), np.sin(yaw)
            rotations = np.column_stack((a, b, -b, a)).reshape(-1, 2, 2)
            moved = source @ rotations + xy[:, None, :]
            ids, squared = self.tree.knnSearch(np.ascontiguousarray(moved.reshape(-1, 2), dtype=np.float32),
                                               1, params={"checks": 28})
            squared = squared.reshape(len(seeds), -1)
            ordered = np.partition(squared, (lower, lower + 1), axis=1)
            quantile = ordered[:, lower] + (rank - lower) * (ordered[:, lower + 1] - ordered[:, lower])
            matched = squared <= np.minimum(85**2, quantile)[:, None]
            counts = matched.sum(axis=1)
            valid &= counts >= 40
            weight = matched[:, :, None]
            targets = self.surface[ids.reshape(len(seeds), -1)]
            size = np.maximum(1, counts[:, None])
            pivot = (moved * weight).sum(axis=1) / size
            center = (targets * weight).sum(axis=1) / size
            first = (moved - pivot[:, None, :]) * weight
            second = targets - center[:, None, :]
            u, _, vt = np.linalg.svd(first.transpose(0, 2, 1) @ second)
            adjust = vt.transpose(0, 2, 1) @ u.transpose(0, 2, 1)
            valid &= np.linalg.det(adjust) >= 0
            yaw = yaw + np.arctan2(adjust[:, 1, 0], adjust[:, 0, 0])
            xy = (adjust @ (xy - pivot)[:, :, None])[:, :, 0] + center
        if time.monotonic() < deadline:
            yield from np.column_stack((xy[valid], yaw[valid]))

    def _neighbors(self, rotated: np.ndarray, lidar: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ids, squared = self.tree.knnSearch(np.ascontiguousarray(rotated + lidar, dtype=np.float32),
                                           1, params={"checks": 28})
        return ids[:, 0], squared[:, 0]

    def _wall_axes(self, indices: np.ndarray, squared: np.ndarray):
        normals, on_wall = self.wall_normals
        ids = np.unique(indices[squared <= 35**2])
        support = normals[ids[on_wall[ids]]]
        strengths, axes = np.linalg.eigh(support.T @ support)
        if strengths[-1] > 0:
            return axes, np.clip((strengths / strengths[-1] - .18) / .14, 0, 1)
        return None

    def _fit(self, source: np.ndarray, guess: Pose, alignment, constrain_motion: bool,
             *, verify_projection: bool = False) -> _Match | None:
        x, y, yaw = alignment
        prior = np.array(guess.lidar()[:2])
        lidar = np.array((x, y))
        shift = np.linalg.norm(lidar - prior)
        turn = abs(yaw_delta(yaw, guess.yaw))
        if shift > 75 or turn > math.radians(10):
            return None
        a, b = math.cos(yaw), math.sin(yaw)
        rotated = source @ ((a, b), (-b, a))
        indices, residuals = self._neighbors(rotated, lidar)
        axes, weak = None, False
        if constrain_motion or verify_projection:
            basis = self._wall_axes(indices, residuals)
            if basis is None:
                return None
            axes, weight = basis
            weak = weight[0] < .75
        if constrain_motion:
            # A wall constrains displacement across it. Preserve the motion prior along weak axes.
            lidar = prior + axes @ ((axes.T @ (lidar - prior)) * weight)
            if weight[0] < 1:
                indices, residuals = self._neighbors(rotated, lidar)
                shift = np.linalg.norm(lidar - prior)
                basis = self._wall_axes(indices, residuals)
                if basis is None:
                    return None
                axes, checked_weight = basis
                weak |= checked_weight[0] < .75
        inliers = (residuals <= 70**2).mean()
        error = math.sqrt(float(np.median(residuals)))
        supported = inliers >= .58 and error <= 33
        if not supported and (verify_projection or shift > self._wall_shift or turn > self._wall_turn or inliers < .45
                              or not self._has_wall_support(indices, residuals, np.array((x, y)))):
            return None
        # The lattice expands many poses from this result. Keep its scalar math on the Python float path.
        pose = Pose(float(lidar[0]) - AXLE_TO_LIDAR*a, float(lidar[1]) - AXLE_TO_LIDAR*b, float(yaw))
        return _Match(pose, error, bool(supported and not weak), axes)

    def _seed_poses(self, source: np.ndarray, guess: Pose) -> np.ndarray:
        dx, dy, da = self._offsets.T
        headings = guess.yaw + np.radians(da)
        a, b = np.cos(headings)[:, None], np.sin(headings)[:, None]
        x, y = source.T
        world_x = a*(x + AXLE_TO_LIDAR) - b*y + guess.x + dx[:, None]
        world_y = b*(x + AXLE_TO_LIDAR) + a*y + guess.y + dy[:, None]
        gx = np.rint((world_x - self.grid.origin[0]) / CELL_MM).astype(int)
        gy = np.rint((world_y - self.grid.origin[1]) / CELL_MM).astype(int)
        inside = (0 <= gx) & (gx < self.grid.w) & (0 <= gy) & (gy < self.grid.h)
        residual = np.full(gx.shape, 75.0)
        residual[inside] = np.minimum(self.distance_to_wall[gy[inside], gx[inside]], 75)
        chosen = np.argsort(residual.mean(axis=1) + self._offset_cost)[:4]
        return np.column_stack((guess.x + dx[chosen] + a[chosen, 0]*AXLE_TO_LIDAR,
                                guess.y + dy[chosen] + b[chosen, 0]*AXLE_TO_LIDAR, headings[chosen]))

    def recover(self, points: np.ndarray, guess: Pose, deadline: float) -> tuple[Pose, float] | None:
        self.full_support = False
        if time.monotonic() >= deadline:
            return None
        ranges = np.linalg.norm(points, axis=1)
        useful = (ranges > 250) & (ranges < 2600)
        cloud = points[useful]
        source = cloud[::2]
        if len(source) < 48:
            return None
        matches = []
        for alignment in self._align(source, self._seed_poses(cloud[::3], guess), deadline):
            if time.monotonic() >= deadline:
                return None
            if match := self._fit(source, guess, alignment, True, verify_projection=True):
                matches.append(match)
        if not matches:
            return None
        best = min(matches, key=lambda match: match.error)
        lidar = np.array(best.pose.lidar()[:2])
        angle_resolution = math.atan2(CELL_MM, float(np.median(ranges[useful][::2])))
        for match in matches:
            if match.error > best.error + CELL_MM / 4:
                continue
            weak, across = best.axes.T @ (np.array(match.pose.lidar()[:2]) - lidar)
            if (abs(across) > CELL_MM or (best.full_support and abs(weak) > CELL_MM)
                    or abs(yaw_delta(match.pose.yaw, best.pose.yaw)) > angle_resolution
                    or not self.grid.clear(match.pose)):
                return None
        if not best.full_support:
            direction = best.axes[:, 0]
            lidar += direction * (direction @ (np.array(guess.lidar()[:2]) - lidar))
            # The weak-axis anchor is the final pose. Check its actual fit and footprint.
            anchored = self._fit(source, guess, (*lidar, best.pose.yaw), False, verify_projection=True)
            if anchored is None or not self.grid.clear(anchored.pose) or time.monotonic() >= deadline:
                return None
            return anchored.pose, anchored.error
        if time.monotonic() >= deadline:
            return None
        self.full_support = best.full_support
        return best.pose, best.error
