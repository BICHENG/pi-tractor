"""Ordered course crossings from a completed LiDAR run."""

from dataclasses import dataclass
import math

import numpy as np

from course_map import Pose, yaw_delta


def relative_to(center: Pose, position: Pose) -> tuple[float, float]:
    a, b = math.cos(center.yaw), math.sin(center.yaw)
    x, y = position.x - center.x, position.y - center.y
    return a*x + b*y, -b*x + a*y


def winding(trace: np.ndarray, center: np.ndarray, *, closed: bool = False) -> float:
    offsets = np.asarray(trace)[:, :2] - center
    if closed:
        offsets = np.vstack((offsets, offsets[0]))
    angles = np.unwrap(np.arctan2(offsets[:, 1], offsets[:, 0]))
    return float((angles[-1] - angles[0]) / math.tau)


@dataclass(frozen=True)
class CourseGate:
    pose: Pose
    finish: bool = False

    def contains(self, position: Pose, *, slack: int = 0) -> bool:
        ahead, side = relative_to(self.pose, position)
        return (abs(ahead) <= 55 + slack and abs(side) <= (150 if self.finish else 205) + slack
                and abs(yaw_delta(position.yaw, self.pose.yaw)) <= math.radians(22 + slack/5))

    def distance(self, position: Pose) -> float:
        ahead, side = relative_to(self.pose, position)
        return math.hypot(ahead, .48*side) + 230 * abs(yaw_delta(position.yaw, self.pose.yaw))


class CourseRoute:
    def __init__(self, reference: np.ndarray, home: Pose, direction: int, index: int = 0):
        reference = np.asarray(reference, dtype=float)
        if reference.ndim != 2 or reference.shape[1] != 3 or len(reference) < 3 or not np.isfinite(reference).all():
            raise ValueError("The saved course trace has invalid poses")
        center = reference[:, :2].mean(axis=0)
        if (np.linalg.norm(reference[0, :2] - reference[-1, :2]) > 330
                or np.linalg.norm(reference[:, :2] - center, axis=1).min() < 220
                or abs(winding(reference, center, closed=True) - direction) > .04):
            raise ValueError("The saved trace does not enclose the course")

        separation = np.linalg.norm(reference[:, :2] - (home.x, home.y), axis=1)
        heading = np.abs((reference[:, 2] - home.yaw + math.pi) % math.tau - math.pi)
        candidates = np.flatnonzero((separation <= 280) & (heading <= math.radians(38)))
        if not len(candidates):
            raise ValueError("The start pose is too far from the saved course trace")
        nearest = candidates[np.argmin(separation[candidates] + 100*heading[candidates])]
        finish = Pose(*home.project(140, 0), home.yaw)
        positions = np.vstack((reference[nearest:], reference[:nearest], (finish.x, finish.y, finish.yaw)))
        length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1))]
        gates = []
        for along in np.arange(850, length[-1] - 400, 850):
            middle, back, forward = np.searchsorted(length, (along, along-120, along+120))
            x, y = positions[middle, :2]
            dx, dy = positions[forward, :2] - positions[back, :2]
            gates.append(CourseGate(Pose(float(x), float(y), math.atan2(dy, dx))))
        gates.append(CourseGate(finish, finish=True))
        if not 0 <= index <= len(gates):
            raise ValueError("The saved course gate is out of range")
        self.reference = reference
        self.home = home
        self.center = center
        self.direction = direction
        self.gates = tuple(gates)
        self.index = index

    def advance(self, position: Pose) -> bool:
        if self.index < len(self.gates) and self.gates[self.index].contains(position, slack=28):
            self.index += 1
            return True
        return False

    def at_start(self, position: Pose) -> bool:
        return (self.gates[-1].contains(position, slack=28)
                or (math.hypot(position.x - self.home.x, position.y - self.home.y) <= 25
                    and abs(yaw_delta(position.yaw, self.home.yaw)) <= math.radians(22)))

    def done(self, position: Pose, trace) -> bool:
        if self.index != len(self.gates) or len(trace) < 3:
            return False
        ahead, side = relative_to(self.home, position)
        return (0 <= ahead <= 300 and abs(side) <= 260
                and abs(yaw_delta(position.yaw, self.home.yaw)) <= math.radians(25)
                and abs(winding(np.asarray(trace), self.center) - self.direction) <= .05)
