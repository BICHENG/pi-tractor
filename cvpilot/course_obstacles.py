"""Remember mapped obstacles for one attempt and confirm them with live LiDAR."""

from dataclasses import dataclass
import math
import time

import numpy as np

from course_map import AXLE_TO_LIDAR, BODY_MM, Passage, Pose
from course_trial import TrialBlocked, compact_returns, pillar_color
from mapped_course import LIVE_CLEARANCE_MM


@dataclass
class Obstacle:
    x: float
    y: float
    width: float
    station: int
    sequence: int
    color: str | None = None


class RoundObstacles:
    def __init__(self, line, registration, *, colored: bool = False):
        self.line = line
        self.grid = registration.grid
        self.wall_distance = registration.distance_to_wall
        self.items: list[Obstacle] = []
        self.camera = None
        if colored:
            from bev_segmentation import SharedFrameSource, build_hsv_ranges, load_config

            self.camera = SharedFrameSource()
            self.colors = build_hsv_ranges(load_config())

    def observe(self, scan, pose):
        sequence = scan["sequence"]
        lidar = Pose(*pose.lidar())
        discoveries = []
        frame = None
        read_camera = False
        for target in compact_returns(scan):
            x, y, width = target
            if x <= 60:
                continue
            world_x, world_y = lidar.project(x, y)
            gx, gy, _ = self.grid.index(Pose(world_x, world_y, 0))
            if (not (0 <= gx < self.grid.w and 0 <= gy < self.grid.h)
                    or not self.grid.free[gy, gx] or self.wall_distance[gy, gx] < 45):
                continue
            nearby = (item for item in self.items if item.sequence != sequence
                      and math.hypot(item.x-world_x, item.y-world_y) <= 85)
            item = min(nearby, key=lambda item: math.hypot(item.x-world_x, item.y-world_y), default=None)
            color = None if item is None else item.color
            if self.camera is not None and color is None and x >= 130:
                if not read_camera:
                    read_camera, frame = True, self.camera.read()
                if frame is not None and time.monotonic() < frame.valid_until:
                    color = pillar_color(frame.image, target, self.colors)
            if item is None:
                station = int(np.argmin(np.sum((self.line.xy - (world_x, world_y))**2, axis=1)))
                item = Obstacle(world_x, world_y, width, station, sequence, color)
                self.items.append(item)
                discoveries.append(item)
            else:
                if item.color is None and color is not None:
                    discoveries.append(item)
                item.color, item.sequence = color, sequence
                item.x = .7 * item.x + .3 * world_x
                item.y = .7 * item.y + .3 * world_y
                item.width = max(item.width, width)
                item.station = int(np.argmin(np.sum((self.line.xy - (item.x, item.y))**2, axis=1)))
        return discoveries

    def ahead(self, pose, station, sequence, radii, desired):
        targets = []
        for item in self.items:
            distance = (self.line.stations[item.station] - station) % self.line.length
            if distance > self.line.length - 180:
                distance -= self.line.length
            if distance <= 900:
                targets.append((distance, item))
        if not targets:
            return desired, math.inf, None

        distance, item = min(targets, key=lambda target: (sequence - target[1].sequence > 3, target[0]))
        live = sequence - item.sequence <= 3 or (distance <= 65 and sequence - item.sequence <= 15)
        if not live and distance <= 400:
            return desired, distance, None
        if live and self.camera is not None and item.color is None:
            if distance <= 300:
                raise TrialBlocked("The live marker color could not be confirmed before passing")
            return desired, distance, None

        axis = float(self.line.yaw[item.station])
        along = np.array([math.cos(axis), math.sin(axis)])
        lateral = np.array([-along[1], along[0]])
        marker = np.array((item.x, item.y))
        offset = BODY_MM[2] + item.width / 2 + LIVE_CLEARANCE_MM
        sides = (-1,) if item.color == "RED" else (1,) if item.color == "GREEN" else (-1, 1)
        goals = [(side, marker + side * offset * lateral) for side in sides]
        goals.sort(key=lambda candidate: np.linalg.norm(candidate[1] - self.line.xy[item.station]))
        for side, crossing in goals:
            if not self.grid.clear(Pose(*(crossing - AXLE_TO_LIDAR * along), axis)):
                continue
            goal = crossing + 240 * along
            x, y = (goal - (pose.x, pose.y)) @ ((math.cos(pose.yaw), -math.sin(pose.yaw)),
                                                 (math.sin(pose.yaw), math.cos(pose.yaw)))
            if x <= 40:
                return desired, distance, None
            bend = 2 * y / (x*x + y*y)
            steer = float(np.clip(-bend * radii[0 if bend > 0 else 1], -1, 1))
            passage = (Passage(item.x, item.y, axis, side, crossing_offset=offset,
                               following_clearance=AXLE_TO_LIDAR - BODY_MM[0]) if live else None)
            return steer, distance, passage
        if distance <= 350:
            raise TrialBlocked("No mapped clearance on the obstacle's passing side")
        return desired, distance, None

    def summary(self):
        return [{"position_mm": [round(item.x, 1), round(item.y, 1)],
                 "width_mm": round(item.width, 1), "color": item.color} for item in self.items]
