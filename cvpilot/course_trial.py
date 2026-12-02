#!/usr/bin/env python3
"""Run one bounded field trial using the on-board LiDAR and chassis lease."""

from __future__ import annotations

import argparse
from configparser import ConfigParser
from http.client import HTTPConnection
import json
import math
import time


# The LiDAR is forward of the rear axle. These conservative bounds include margin.
AXLE_BEHIND_LIDAR_MM = 95
REAR_BOUND_MM = -195
FRONT_BOUND_MM = 105
HALF_WIDTH_MM = 130
OUTER_OFFSET_MM = 320
SCAN_DEADLINE_S = 0.18
FIELD_RATE = 600
TAIL_CLEAR_COUNTS = 1150
STEERING_RADII_MM = (290, 425, 650)


class TrialBlocked(RuntimeError):
    pass


def fetch_scan(after: int = -1) -> tuple[dict, float]:
    requested_at = time.monotonic()
    conn = HTTPConnection("127.0.0.1", 8766, timeout=0.15)
    try:
        headers = {"X-Pi-Tractor-Lidar-After": str(after)} if after >= 0 else {}
        conn.request("GET", "/lidar/scan", headers=headers)
        with conn.getresponse() as response:
            scan = json.load(response)
    finally:
        conn.close()
    if (scan.get("status") != "live" or not scan.get("course") or not scan.get("points")
            or scan["hz"] < 8 or scan["sequence"] == after):
        return {}, 0
    stamp = scan.get("scan_monotonic_ns")
    decoded_at = stamp / 1_000_000_000 if stamp is not None else requested_at - scan["age_ms"] / 1000
    if not 0 <= time.monotonic() - decoded_at <= 0.135:
        return {}, 0
    return scan, decoded_at + SCAN_DEADLINE_S


def front_wall(segments: list[list[int]], *, max_slope: float = .4) -> float | None:
    fits = []
    for x0, y0, x1, y1 in segments:
        if abs(y1 - y0) >= 350 and abs(x1 - x0) < max_slope * abs(y1 - y0) and y0 * y1 <= 0:
            x = x0 - y0 * (x1 - x0) / (y1 - y0)
            if x > 0:
                fits.append(x)
    return min(fits, default=None)


def wall_heading(segments: list[list[int]]) -> float:
    x, y, weight = 0.0, 0.0, 0.0
    for x0, y0, x1, y1 in segments:
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length >= 350:
            angle = 4 * math.atan2(dy, dx)
            x += length * math.cos(angle)
            y += length * math.sin(angle)
            weight += length
    if weight < 650 or math.hypot(x, y) < 0.75 * weight:
        raise TrialBlocked("track axes are ambiguous")
    return math.degrees(math.atan2(y, x)) / 4


def outer_lane(course: dict, side: str, offset: float = OUTER_OFFSET_MM) -> float:
    wall = course[side]
    side_sign = -1 if side == "right" else 1
    if wall is None:
        approaches = []
        for x0, y0, x1, y1 in course["segments"]:
            dx, dy = x1 - x0, y1 - y0
            if dx < 280 or abs(dy) > 0.84 * dx or not x0 - 120 <= 0 <= x1:
                continue
            intercept = y0 - x0 * dy / dx
            if side_sign * intercept > 0:
                approaches.append((abs(intercept), math.atan2(dy, dx)))
        distance, angle = min(approaches, default=(offset, 0))
    else:
        distance, angle = wall["mm"], math.radians(wall["heading_deg"])
    target_y = side_sign * (distance - offset) + 410 * math.tan(angle)
    return max(-0.65, min(0.65, -target_y / 310))


def pose_on_arc(travel: float, steer: float, radius: float) -> tuple[float, float, float, float]:
    curvature = -steer / radius
    if not curvature:
        return travel, 0, 0, 1
    yaw = travel * curvature
    sine, cosine = math.sin(yaw), math.cos(yaw)
    x = sine / curvature + AXLE_BEHIND_LIDAR_MM * (cosine - 1)
    y = (1 - cosine) / curvature + AXLE_BEHIND_LIDAR_MM * sine
    return x, y, sine, cosine


def clears_crossing(steer: float, axis: float, forward: float, lateral: float,
                    width: float, obstacle_side: int) -> bool:
    a, b = math.cos(axis), math.sin(axis)
    for radius in STEERING_RADII_MM:
        for travel in range(20, 301, 20):
            x, y, _, _ = pose_on_arc(travel, steer, radius)
            if a * x + b * y >= forward:
                margin = obstacle_side * (lateral + b * x - a * y) - width * 0.5
                if margin < 115:
                    return False
                break
    return True


def swept_path_clear(scan: dict, steer: float) -> bool:
    heading = scan["course"]["forward_deg"]
    points = []
    rays = scan["points"]
    for index, (angle, distance) in enumerate(rays):
        theta = math.radians(angle / 100 - heading)
        x, y = distance * math.cos(theta), -distance * math.sin(theta)
        # The rear wheel and chassis remain in this measured body-relative sector.
        if not distance or (-168 <= x < 0 and abs(y) < 88 and distance < 185):
            continue
        if x < 0 and distance < 200:
            neighbors = rays[max(0, index-1):index] + rays[index+1:index+2]
            # Screen isolated near-body reflections without filtering forward returns.
            if not any(r and abs(r - distance) <= 24 and abs(a - angle) <= 180 for a, r in neighbors):
                continue
        points.append((x, y))
    # Test several curvature estimates because the steering travel is asymmetric.
    for radius in STEERING_RADII_MM:
        for travel in (0, 65, 130, 195):
            origin_x, origin_y, sine, cosine = pose_on_arc(travel, steer, radius)
            for x, y in points:
                dx, dy = x - origin_x, y - origin_y
                along, across = dx * cosine + dy * sine, -dx * sine + dy * cosine
                if REAR_BOUND_MM <= along <= FRONT_BOUND_MM and abs(across) <= HALF_WIDTH_MM:
                    # A forward trial can leave a point already beside the rear bumper.
                    # Keep checking that it clears the narrower body as the tail swings.
                    if x < -70 and along <= x + 2 and 85 <= abs(across) and abs(y) <= HALF_WIDTH_MM:
                        continue
                    return False
    return True


class WallTrial:
    def __init__(self, direction: str, corner: bool) -> None:
        self.direction = 1 if direction == "ccw" else -1
        self.outer = "right" if direction == "ccw" else "left"
        self.corner = corner
        self.enclosing_frames = 0
        self.heading = None
        self.turn_degrees = 0.0
        self.phase = "approach"

    def steer(self, scan: dict) -> tuple[float, str | None]:
        course = scan.get("course")
        if course is None or course["front_mm"] is None:
            raise TrialBlocked("front coverage or LiDAR heading is missing")
        if course["front_mm"] < 160:
            raise TrialBlocked(f'front clearance {course["front_mm"]} mm')
        outer = course[self.outer]
        ahead = front_wall(course["segments"])
        if self.phase == "approach":
            if outer is None and (not self.corner or ahead is None or ahead > 620):
                raise TrialBlocked(f"{self.outer} outer wall is missing")
            if ahead is not None and ahead <= (620 if self.corner else 525):
                if not self.corner:
                    return 0, "end_of_straight"
                self.enclosing_frames += 1
            else:
                self.enclosing_frames = 0
            if self.enclosing_frames >= 2:
                self.phase = "turn"
                self.heading = wall_heading(course["segments"])
            elif outer is None:
                raise TrialBlocked("The outer wall is missing before a confirmed turn")
        if self.phase == "turn":
            heading = wall_heading(course["segments"])
            change = (self.heading - heading + 45) % 90 - 45
            if abs(change) > 13:
                raise TrialBlocked("wall heading changed discontinuously")
            self.heading = heading
            self.turn_degrees += self.direction * change
            if self.turn_degrees < -10:
                raise TrialBlocked("turning in the wrong direction")
            if self.turn_degrees >= 81 and outer is not None and abs(outer["heading_deg"]) <= 19:
                return 0, "corner_completed"
            if self.turn_degrees > 104:
                raise TrialBlocked("outer wall was not acquired after turning")
            steer = -self.direction * (0.92 if self.turn_degrees < 66 else 0.63)
        else:
            steer = outer_lane(course, self.outer)
        return steer, None

    def evaluate(self, scan: dict, count: int = 0) -> tuple[float, str | None]:
        steer, completed = self.steer(scan)
        if completed is None and not swept_path_clear(scan, steer):
            raise TrialBlocked("a LiDAR return occupies the next vehicle footprint")
        return steer, completed


def stationary(state: dict) -> bool:
    return state.get("status") == "ok" and all(state.get(field) == 0 for field in
               ("motor_enable", "motor_pwm", "measured_encoder_rate", "target_encoder_rate"))


def steering_request(fraction: float, *, gamma: float, left_raw: float, right_raw: float, reverse: bool) -> float:
    use_left_limit = (fraction < 0) != reverse
    limit = left_raw if use_left_limit else right_raw
    return math.copysign((abs(fraction) * limit) ** (1 / gamma), fraction)


def compact_returns(scan: dict) -> list[tuple[float, float, float]]:
    clusters = []
    group = []
    forward = scan["course"]["forward_deg"]

    def finish() -> None:
        if len(group) < 4:
            return
        xs, ys = zip(*group)
        width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        x, y = sum(xs) / len(xs), sum(ys) / len(ys)
        if 18 <= width <= 110 and -260 <= x <= 880 and abs(y) <= 520:
            clusters.append((x, y, width))

    prior_angle = None
    for angle, distance in scan["points"]:
        a = math.radians(angle / 100 - forward)
        point = distance * math.cos(a), -distance * math.sin(a)
        # Group the original scan before testing the physical dimensions of an object.
        valid = 120 <= distance <= 3200
        if group and (not valid or abs(angle - prior_angle) > 180 or math.dist(group[-1], point) > 60):
            finish()
            group = []
        if valid:
            group.append(point)
            prior_angle = angle
    finish()
    return clusters


def pillar_color(image, position: tuple[float, float, float], ranges) -> str | None:
    import cv2
    import numpy as np

    portrait = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    h, w = portrait.shape[:2]
    hsv = cv2.cvtColor(portrait, cv2.COLOR_BGR2HSV)
    expected = w * (0.5 - 0.53 * math.atan2(position[1], position[0]))
    scores: dict[str, float] = {}
    for color in ("RED", "GREEN"):
        mask = np.zeros((h, w), dtype=np.uint8)
        for lower, upper in ranges[color]:
            if color == "GREEN":
                upper = upper.copy()
                upper[0] = max(upper[0], 84)
            mask |= cv2.inRange(hsv, lower, upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            x, y, bw, bh = cv2.boundingRect(contour)
            delta = abs(expected - (x + bw / 2))
            if area < 32 or bh < 8 or bw > 1.25 * bh or area < 0.52 * bw * bh:
                continue
            if delta > w * 0.155 or not h * 0.33 <= y + bh <= h * 0.79:
                continue
            scores[color] = max(scores.get(color, 0), area / (1 + delta / 40))
    if not scores:
        return None
    color = max(scores, key=scores.get)
    other = "GREEN" if color == "RED" else "RED"
    return color if scores[color] > max(38, 1.7 * scores.get(other, 0)) else None


class PillarTrial:
    def __init__(self, camera, ranges, outer: str) -> None:
        self.camera = camera
        self.ranges = ranges
        self.outer = outer
        self.color = None
        self.track = None
        self.confirmations = 0
        self.tail_start = None
        self.crossing_axis = None
        self.turn_degrees = 0.0
        self.phase = "pillar"

    def evaluate(self, scan: dict, count: int = 0) -> tuple[float, str | None]:
        course = scan.get("course")
        if course is None or course["front_mm"] is None:
            raise TrialBlocked("front coverage or LiDAR heading is missing")
        clusters = compact_returns(scan)
        if self.track is None:
            candidates = [obj for obj in clusters if 180 <= obj[0] <= 830 and abs(obj[1]) <= 470]
            target = min(candidates, key=lambda obj: math.hypot(*obj[:2]), default=None)
        else:
            target = min(clusters, key=lambda obj: math.dist(obj[:2], self.track[:2]), default=None)
            if target is not None and math.dist(target[:2], self.track[:2]) > 100:
                target = None
        if target is None and self.tail_start is None:
            raise TrialBlocked("no continuous LiDAR pillar track")
        if target is None:
            if count - self.tail_start >= TAIL_CLEAR_COUNTS:
                return 0, "pillar_passed"
            steer = outer_lane(course, self.outer, offset=290)
            if swept_path_clear(scan, steer):
                return steer, None
            raise TrialBlocked("the tail clearance maneuver is blocked")
        self.track = target
        x, y, width = target
        if self.confirmations < 4:
            frame = self.camera.read()
            color = pillar_color(frame.image, target, self.ranges) if frame and time.monotonic() < frame.valid_until else None
            if color is None or self.color is not None and color != self.color:
                self.color, self.confirmations = None, 0
                raise TrialBlocked("camera and LiDAR do not agree on the pillar color")
            self.color = color
            self.confirmations += 1
        obstacle_side = 1 if self.color == "RED" else -1
        nearest_side = obstacle_side * y - width * 0.5
        if self.crossing_axis is not None or (nearest_side < 55 and x >= 350):
            return self.change_lane(scan, target, obstacle_side)
        if x <= -195 and nearest_side > 115:
            return 0, "pillar_passed"
        if x <= -60 and nearest_side >= 125 and self.tail_start is None:
            self.tail_start = count
        if self.tail_start is not None and count - self.tail_start >= TAIL_CLEAR_COUNTS and x < 0:
            return 0, "pillar_passed"
        if nearest_side < 55:
            raise TrialBlocked("pillar lies across the approach to its required passing side")
        bias = max(0.0, min(0.6, (156 - nearest_side) / 100)) if x > 20 else 0.0
        choices = [obstacle_side * steering for steering in
                   (bias, max(bias, 0.2), max(bias, 0.4), max(bias, 0.6), 0.85)]
        if nearest_side >= 138 or self.tail_start is not None:
            correction = outer_lane(course, self.outer, offset=280)
            choices = [correction, correction * 0.7, *choices]
        for steering in choices:
            if swept_path_clear(scan, steering):
                return steering, None
        raise TrialBlocked("no clear path on the required side of the pillar")

    def change_lane(self, scan: dict, target: tuple[float, float, float],
                    obstacle_side: int) -> tuple[float, str | None]:
        angle = wall_heading(scan["course"]["segments"])
        if self.crossing_axis is None:
            self.crossing_axis = angle
        else:
            change = (angle - self.crossing_axis + 45) % 90 - 45
            if abs(change) > 13:
                raise TrialBlocked("could not track the course axis during the lane change")
            self.crossing_axis += change
        self.phase = "lane_change"
        theta = math.radians(self.crossing_axis)
        a, b = math.cos(theta), math.sin(theta)
        x, y, width = target
        forward, lateral = a * x + b * y, -b * x + a * y
        margin = obstacle_side * lateral - width * 0.5
        if forward <= -195 and margin >= 115:
            return 0, "pillar_passed"
        if forward <= 0 and margin < 115:
            raise TrialBlocked("the required passing side has insufficient clearance")
        target_forward = max(230, forward - 335) if margin < 145 else max(350, forward + 95)
        target_lateral = lateral - obstacle_side * (HALF_WIDTH_MM + width * 0.5 + 30)
        goal_x = a * target_forward - b * target_lateral + AXLE_BEHIND_LIDAR_MM
        goal_y = b * target_forward + a * target_lateral
        if goal_x <= 75:
            raise TrialBlocked("lane change goal is behind the chassis")
        steer = max(-0.95, min(0.95, -740 * goal_y / (goal_x * goal_x + goal_y * goal_y)))
        choices = (steer, min(0.95, max(-0.95, steer + 0.16 * obstacle_side)), steer * 0.72)
        if margin < 145:
            choices += (0, *(obstacle_side * strength for strength in (0.55, 0.70, 0.85, 0.95)))
        for candidate in choices:
            if not swept_path_clear(scan, candidate):
                continue
            if 0 < forward <= 220 and not clears_crossing(candidate, theta, forward, lateral, width, obstacle_side):
                continue
            return candidate, None
        raise TrialBlocked("the required lane change has no clear swept path")


def field_trial(args: argparse.Namespace) -> int:
    from a733_chassis_ws import DEFAULT_CONFIG, FIELD_CONTROL_PRIORITY, daemon_request, reply_json
    from bev_segmentation import (DEFAULT_MAX_TARGET_CNT_S, DEFAULT_WS_URL, SharedFrameSource, VehicleIO,
                                  build_hsv_ranges, load_config, ws_frame, ws_recv)

    def state() -> dict:
        return json.loads(reply_json(daemon_request("state")))

    outer_key = "right" if args.direction == "ccw" else "left"
    pilot = (PillarTrial(SharedFrameSource(), build_hsv_ranges(load_config()), outer_key)
             if args.pillar else WallTrial(args.direction, args.corner))
    initial = state()
    if not stationary(initial):
        raise TrialBlocked("chassis must begin stationary")
    previous_seq = -1
    ready_by = time.monotonic() + 3
    settled = 0
    last_block = "four fresh and clear scans did not arrive"
    while settled < 4 and time.monotonic() < ready_by:
        scan, _ = fetch_scan(previous_seq)
        if scan:
            previous_seq = scan["sequence"]
            if not stationary(current := state()) or current["count"] != initial["count"]:
                raise TrialBlocked("chassis moved during preflight")
            preview = pilot if args.pillar else WallTrial(args.direction, args.corner)
            try:
                steer, completed = preview.evaluate(scan, initial["count"])
                if completed:
                    raise TrialBlocked(completed)
                settled += 1
            except TrialBlocked as error:
                last_block = str(error)
                settled = 0
        time.sleep(0.027)
    if settled < 4:
        raise TrialBlocked(last_block)
    print(json.dumps({"event": "ready", "count": initial["count"], "front_mm": scan["course"]["front_mm"],
                      "outer_mm": (scan["course"][outer_key] or {}).get("mm"),
                      "pillar": getattr(pilot, "color", None), "steering": round(steer, 3)}), flush=True)
    if not args.execute:
        return 0

    vehicle = VehicleIO(control_priority=FIELD_CONTROL_PRIORITY)
    if vehicle.config.get("websocket_url", DEFAULT_WS_URL) != DEFAULT_WS_URL:
        raise TrialBlocked("the course trial requires the on-board chassis endpoint")
    max_rate = float(vehicle.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S))
    if not math.isfinite(max_rate) or max_rate < FIELD_RATE:
        raise TrialBlocked("the configured maximum encoder rate is below the trial rate")
    speed_percent = FIELD_RATE * 100 / max_rate
    config = ConfigParser(interpolation=None)
    config.read(DEFAULT_CONFIG)
    servo = config["pwm.steering"]
    steering_limits = dict(gamma=servo.getfloat("steering_gamma"),
                           left_raw=servo.getfloat("steering_left_limit"),
                           right_raw=servo.getfloat("steering_right_limit"),
                           reverse=servo.getboolean("steering_direction_revert"))
    if not (0.1 <= steering_limits["gamma"] <= 5 and 0 < steering_limits["left_raw"] <= 1
            and 0 < steering_limits["right_raw"] <= 1):
        raise TrialBlocked("the configured steering travel is invalid")
    started_at = last_fresh = time.monotonic()
    armed = False
    steps = 0
    why = "travel_limit"
    try:
        vehicle._connect()
        if not vehicle.state.get("control_owner"):
            raise TrialBlocked("the control lease belongs to another operator")
        armed = True
        initial_check = state()
        if not stationary(initial_check) or initial_check["count"] != initial["count"]:
            raise TrialBlocked("chassis moved while the lease was acquired")
        while time.monotonic() - started_at < args.seconds:
            scan, valid_until = fetch_scan(previous_seq)
            now = time.monotonic()
            if now - last_fresh > SCAN_DEADLINE_S:
                raise TrialBlocked("fresh LiDAR sweeps timed out")
            if not scan:
                time.sleep(0.022)
                continue
            previous_seq = scan["sequence"]
            last_fresh = now
            current = state()
            if (current["aux_button_seq"] != initial["aux_button_seq"]
                    or current["aux_sensor_done_seq"] != initial["aux_sensor_done_seq"]):
                raise TrialBlocked("local stop input changed")
            if current["count"] - initial["count"] >= args.counts:
                break
            steer, completed = pilot.evaluate(scan, current["count"])
            if completed is not None:
                why = completed
                break
            request = steering_request(steer, **steering_limits)
            action = vehicle.set_control(request, speed_percent, valid_until=valid_until)
            if action.expired or vehicle.command_feedback is None:
                raise TrialBlocked("drive deadline expired or the control lease was revoked")
            steps += 1
            if steps == 1 or steps % 10 == 0:
                print(json.dumps({"event": pilot.phase, "count": current["count"],
                                  "front_mm": scan["course"]["front_mm"],
                                  "steering": round(steer, 3), "turn_deg": round(pilot.turn_degrees, 1)}), flush=True)
        else:
            why = "time_limit"
    except (OSError, TrialBlocked) as error:
        why = str(error)
    finally:
        if armed and vehicle.sock is not None:
            try:
                vehicle.sock.sendall(ws_frame({"stop": True}))
                ws_recv(vehicle.sock)
            except (OSError, RuntimeError):
                pass
        vehicle.stop()
    stop_by = time.monotonic() + 1.5
    while not stationary(final := state()) and time.monotonic() < stop_by:
        time.sleep(0.06)
    print(json.dumps({"event": "result", "reason": why, "steps": steps, "stopped": stationary(final),
                      "count_delta": final["count"] - initial["count"], "turn_deg": round(pilot.turn_degrees, 1),
                      "final_count": final["count"]}), flush=True)
    expected = (("pillar_passed",) if args.pillar else ("corner_completed",) if args.corner
                else ("travel_limit", "end_of_straight"))
    return 0 if stationary(final) and steps and why in expected else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--direction", choices=("ccw", "cw"), default="ccw")
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument("--corner", action="store_true", help="stop after the first 90-degree corner")
    stage.add_argument("--pillar", action="store_true", help="track and pass a nearby color-confirmed pillar")
    parser.add_argument("--counts", type=int, choices=range(100, 10001), metavar="100–10000", default=1200)
    parser.add_argument("--seconds", type=int, choices=range(1,18), metavar="1–17", default=4)
    try:
        raise SystemExit(field_trial(parser.parse_args()))
    except (OSError, TrialBlocked) as error:
        raise SystemExit(str(error))
