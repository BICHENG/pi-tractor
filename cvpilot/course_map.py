"""Registered point-cloud map and collision-checked Ackermann path search."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
import math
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


def move(pose: Pose, travel_mm: float, steer: float, radii=TURN_RADII) -> Pose:
    if abs(steer) < 1e-9:
        return Pose(*pose.project(travel_mm, 0), pose.yaw)
    curvature = -steer / (radii[0] if steer < 0 else radii[1])
    theta = travel_mm * curvature
    x = math.sin(theta) / curvature
    y = 2 * math.sin(theta / 2) ** 2 / curvature
    return Pose(*pose.project(x, y), yaw_delta(pose.yaw + theta, 0))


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
class Passage:
    marker_x: float
    marker_y: float
    axis: float
    side: int
    # Lateral offset in millimetres between the cluster center and the LiDAR origin.
    crossing_offset: float = 115

    def coordinates(self, x: float, y: float) -> tuple[float, float]:
        c, s = math.cos(self.axis), math.sin(self.axis)
        return c * x + s * y, -s * x + c * y

    def relative(self, pose: Pose) -> tuple[float, float]:
        x, y, _ = pose.lidar()
        ahead, lateral = self.coordinates(x - self.marker_x, y - self.marker_y)
        return ahead, self.side * lateral

    def allows(self, pose: Pose) -> bool:
        ahead, lateral = self.relative(pose)
        return abs(ahead) > 55 or lateral >= self.crossing_offset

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
        self.occupied = np.asarray(occupied, dtype=bool)
        self.h, self.w = free.shape
        unknown_or_occupied = np.ascontiguousarray(~(free.astype(bool) & ~self.occupied), dtype=np.uint8)
        self.body = body
        rear, nose, half_width = body
        extent = math.ceil((max(abs(rear), nose) + half_width + 2 * margin) / CELL_MM)
        samples = np.arange(-extent, extent + 1, dtype=float) * CELL_MM
        gx, gy = np.meshgrid(samples, samples)
        slices = []
        for yaw_bin in range(ANGLE_STEPS):
            yaw = yaw_bin * math.tau / ANGLE_STEPS
            a, b = math.cos(yaw), math.sin(yaw)
            along, across = a * gx + b * gy, -b * gx + a * gy
            kernel = ((rear - margin <= along) & (along <= nose + margin)
                      & (np.abs(across) <= half_width + margin)).astype(np.uint8)
            slices.append(cv2.dilate(unknown_or_occupied, kernel,
                                     borderType=cv2.BORDER_CONSTANT, borderValue=1))
        self.blocked = np.stack(slices)

    def index(self, pose: Pose) -> tuple[int, int, int]:
        x = round((pose.x - self.origin[0]) / CELL_MM)
        y = round((pose.y - self.origin[1]) / CELL_MM)
        yaw = round(pose.yaw / math.tau * ANGLE_STEPS) % ANGLE_STEPS
        return x, y, yaw

    def clear(self, pose: Pose) -> bool:
        x, y, angle = self.index(pose)
        return 0 <= x < self.w and 0 <= y < self.h and not self.blocked[angle, y, x]

    def arc_clear(self, pose: Pose, travel: float, steer: float, passage: Goal,
                  radii=TURN_RADII) -> bool:
        intervals = max(1, math.ceil(abs(travel) / ARC_SAMPLE_MM))
        for i in range(1, intervals + 1):
            sample = move(pose, i * travel / intervals, steer, radii)
            if not self.clear(sample) or not passage.allows(sample):
                return False
        return True

    def surface_points(self) -> np.ndarray:
        iy, ix = self.occupied.nonzero()
        return np.ascontiguousarray(np.column_stack((ix, iy)) * CELL_MM + self.origin,
                                    dtype=np.float32)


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
        nodes.append((pose, parent, action, cost))
        heappush(pending, (cost + heuristic_weight * passage.distance(pose), next(sequence), len(nodes)-1, reversed_))

    push(start, -1, None, 0.0, False)
    expanded = 0
    while pending and expanded < max_nodes and time.monotonic() < deadline:
        _, _, node, reversed_ = heappop(pending)
        pose, parent, action, cost = nodes[node]
        if cost > best[search_key(pose, reversed_)]:
            continue
        expanded += 1
        if action is not None and passage.reached(pose):
            if time.monotonic() >= deadline:
                break
            path = []
            while action is not None:
                path.append(Primitive(pose, *action))
                pose, parent, action, cost = nodes[parent]
            return path[::-1], expanded
        for length, steer in forward_steps + (reverse_steps if parent < 0 else []):
            if parent < 0 and first_step is not None and not first_step(length, steer):
                continue
            model = reverse_radii if length < 0 else radii
            child = move(pose, length, steer, model)
            if not grid.clear(child) or not passage.allows(child):
                continue
            if grid.arc_clear(pose, length, steer, passage, model):
                added = abs(length) * (1 + .15 * abs(steer)) + (45 if length < 0 else 0)
                if clearance_cost is not None:
                    x, y, _ = grid.index(child)
                    added += abs(length) * clearance_cost[y, x]
                push(child, node, (length, steer), cost + added, reversed_ or length < 0)
    return [], expanded


def shoulder_blends(rays: np.ndarray) -> np.ndarray:
    """Find short range ramps between a body echo and a nearby surface."""
    angles, distances = rays.T
    blends = np.zeros(len(rays), dtype=bool)
    for low, high, direction in ((19820, 20380, 1), (33330, 33880, -1)):
        anchors = (angles >= low) & (angles <= high) & (distances >= 42) & (distances <= 80)
        for start in np.flatnonzero(anchors):
            near = distances[[start, (start - direction) % len(rays)]]
            if near.min() < 42 or near.max() > 82 or np.ptp(near) > 8:
                continue
            for count in (4, 3, 2):
                indexes = (start + direction * np.arange(1, count + 4)) % len(rays)
                if np.max(np.abs(np.diff(np.r_[angles[start], angles[indexes]]))) > 160:
                    continue
                middle, far = distances[indexes[:count]], distances[indexes[count:]]
                if not (115 <= far.min() <= far.max() <= 190 and np.ptp(far) <= 6 and far.min() - near.max() >= 45):
                    continue
                steps = np.diff(np.r_[near[0], middle, far[0]])
                if steps[0] > 4 and steps[-1] > 3 and (steps[1:-1] >= 10).all() and (steps <= 40).all():
                    blends[indexes[:count]] = True
                    break
    # One ray at the right shoulder can blend the 60 mm body return into the farther plateau.
    seam = (angles >= 21245) & (angles <= 21325) & (distances >= 100) & (distances <= 135)
    for index in np.flatnonzero(seam):
        if index < 2 or index + 4 > len(rays):
            continue
        angle_step = np.diff(angles[index-2:index+4])
        if not ((-115 <= angle_step) & (angle_step <= -55)).all():
            continue
        near, far = distances[index+1:index+4], distances[index-2:index]
        if (48 <= near.min() <= near.max() <= 72 and np.ptp(near) <= 12
                and 210 <= far.min() <= far.max() <= 248 and np.ptp(far) <= 23):
            blends[index] = True
    return blends


def scan_points(scan: dict, rate: float = 0, steer: float = 0, radii=TURN_RADII) -> np.ndarray:
    rays = np.asarray(scan["points"], dtype=float)
    radians = np.deg2rad(rays[:, 0] / 100 - scan["course"]["forward_deg"])
    points = rays[:, 1, None] * np.column_stack((np.cos(radians), -np.sin(radians)))
    valid = rays[:, 1] > 0
    x, y = points.T
    rear, nose, half_width = BODY_MM
    inside_body = ((x >= rear - AXLE_TO_LIDAR) & (x <= nose - AXLE_TO_LIDAR) & (np.abs(y) < half_width))
    # Repeatable right- and left-rear returns from the chassis within the near field.
    self_return = (x < -70) & (rays[:, 1] < 205)
    self_return |= (x < 0) & (np.abs(y) < 90) & (rays[:, 1] < 125)
    if len(rays) >= 7:
        # The scanner sees the body on both rear shoulders. At an edge, one or two
        # rays can blend the repeatable 60 mm return with the scene behind it.
        angles, distance = rays.T
        for low, high, side in ((20050, 20290, 1), (33540, 33750, -1)):
            inside = (angles >= low) & (angles <= high)
            nearer = np.minimum.reduce([np.roll(distance, side*i) for i in (1, 2, 3)])
            farther = np.maximum.reduce([np.roll(distance, -side*i) for i in (1, 2, 3)])
            self_return |= (inside & (nearer >= 42) & (nearer <= 82) & (farther >= 155)
                            & (distance > nearer + 8) & (distance < np.minimum(152, farther - 14)))
        self_return |= shoulder_blends(rays)
    valid &= ~(self_return & inside_body)
    if rate:
        travel = np.linspace(-rate / scan["hz"], 0, len(points))
        curvature = -steer / (radii[0] if steer < 0 else radii[1])
        if abs(curvature) < 1e-9:
            points[:, 0] += travel
        else:
            yaw = travel * curvature
            cosine, sine = np.cos(yaw), np.sin(yaw)
            moved_x = sine / curvature + AXLE_TO_LIDAR * (cosine - 1)
            moved_y = (1 - cosine) / curvature + AXLE_TO_LIDAR * sine
            points = np.column_stack((moved_x + cosine*x - sine*y, moved_y + sine*x + cosine*y))
    return points[valid]


class Registration:
    def __init__(self, grid: Map):
        self.surface = grid.surface_points()
        if len(self.surface) < 80:
            raise ValueError("The map has too few registered returns")
        # FLANN_INDEX_KDTREE_SINGLE gives exact nearest neighbours for this small 2D map.
        self.tree = cv2.flann_Index(self.surface, {"algorithm": 4, "leaf_max_size": 12})

    def locate(self, points: np.ndarray, guess: Pose) -> tuple[Pose, float] | None:
        ranges = np.linalg.norm(points, axis=1)
        source = points[(ranges > 250) & (ranges < 2600)][::2]
        if len(source) < 48:
            return None
        x, y, yaw = guess.lidar()
        prior = np.array((x, y))
        for _ in range(7):
            a, b = math.cos(yaw), math.sin(yaw)
            moved = source @ np.array(((a, b), (-b, a))) + (x, y)
            indices, residuals = self.tree.knnSearch(np.ascontiguousarray(moved, dtype=np.float32),
                                                     1, params={"checks": 28})
            residuals = residuals[:, 0]
            matched = residuals <= min(85**2, float(np.quantile(residuals, .72)))
            if matched.sum() < 40:
                return None
            first = moved[matched]
            second = self.surface[indices[matched, 0]]
            pivot, target = first.mean(axis=0), second.mean(axis=0)
            u, _, vt = np.linalg.svd((first - pivot).T @ (second - target))
            adjust = vt.T @ u.T
            if np.linalg.det(adjust) < 0:
                return None
            yaw += math.atan2(adjust[1, 0], adjust[0, 0])
            x, y = (np.array((x, y)) - pivot) @ adjust.T + target
        inliers = (residuals <= 70**2).mean()
        error = math.sqrt(float(np.median(residuals)))
        if inliers < .58 or error > 33 or np.linalg.norm(np.array((x, y)) - prior) > 75:
            return None
        if abs(yaw_delta(yaw, guess.yaw)) > math.radians(10):
            return None
        return Pose(x - AXLE_TO_LIDAR*math.cos(yaw), y - AXLE_TO_LIDAR*math.sin(yaw), yaw), error
