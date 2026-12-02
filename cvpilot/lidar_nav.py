#!/usr/bin/env python3
"""Drive successive laps using the forward LiDAR, and record the same scans for mapping."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np

from course_benchmark import BENCHMARK_DIRECTORY, MODES, CourseBenchmark, read_events
from course_map import AXLE_TO_LIDAR, BODY_MM, CELL_MM, Map, Pose, Registration, assemble, move, scan_points, yaw_delta
from course_speed import DEFAULT_CALIBRATION, SpeedCalibration, curvature, stopping_distance
from course_trial import TrialBlocked, WallTrial, fetch_scan, stationary
from mapped_course import FORWARD_RATE, LIVE_CLEARANCE_MM, FieldRun, record


DEFAULT_MAP = BENCHMARK_DIRECTORY.parent / "map.npz"
START_RADIUS_MM = 150
PREVIEW_MM = 180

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
        if (math.hypot(pose.x - self.last_fused.x, pose.y - self.last_fused.y) < 120
                and abs(yaw_delta(pose.yaw, self.last_fused.yaw)) < math.radians(15)):
            return False
        self.evidence.observe(pose, [points])
        self.grid = self.evidence.grid()
        self.registration = Registration(self.grid)
        self.last_fused = pose
        return True


class Laps:
    def __init__(self, home: Pose, direction: int, target: int):
        self.home, self.direction, self.target = home, direction, target
        self.previous = home
        self.turned = 0.0
        self.times: list[float] = []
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
                     "runs": np.column_stack((np.diff(boundaries), cells[boundaries[:-1]])).ravel().tolist()}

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


def local_drive(runner: FieldRun, points, desired: float, state: dict, valid_until: float,
                calibration: SpeedCalibration | None, *, slow: bool = False) -> tuple[float, int, float]:
    measured, target = state["measured_encoder_rate"], state["target_encoder_rate"]
    braking = stopping_distance(max(FORWARD_RATE, abs(measured)))
    curvature_limit = math.inf
    if calibration is not None:
        braking, curvature_limit = calibration.current_limits(measured, target)
        if abs(measured) > 1000 and not runner.feasible(points, braking, runner.previous_steer,
                                                       margin=LIVE_CLEARANCE_MM):
            raise TrialBlocked("The current speed has no verified braking arc")
    choices = sorted(dict.fromkeys((desired, 0, -.32, .32, -.65, .65, -.92, .92)),
                     key=lambda steer: abs(steer - desired))
    for steer in choices:
        bend = curvature(steer, runner.radii)
        if bend > curvature_limit:
            continue
        travel = max(braking, PREVIEW_MM)
        if not runner.feasible(points, travel, steer, margin=LIVE_CLEARANCE_MM):
            continue
        rate = FORWARD_RATE
        if calibration is not None:
            candidates = calibration.eligible([0, travel], [bend, bend], 0, error=runner.registration_error_mm,
                                              tracking=0, heading=abs(steer-desired),
                                              seconds_left=valid_until-time.monotonic())
            for band in candidates:
                if band is calibration.bands[0] or (runner.registration_full_support and not slow):
                    if runner.feasible(points, max(travel, band.preview), steer, margin=LIVE_CLEARANCE_MM):
                        rate = band.target
                        break
            else:
                continue
        return steer, rate, travel
    raise TrialBlocked("No forward arc with verified braking clearance")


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
    home = runner.pose
    laps = Laps(home, 1 if args.direction == "ccw" else -1, args.laps)
    start_evidence = CourseEvidence()
    start_evidence.observe(home, [scan_points(scan) for scan in scans])
    start_registration = Registration(start_evidence.grid())
    benchmark.metadata.update(start_pose=[home.x, home.y, home.yaw], target_laps=args.laps, direction=args.direction,
                              chassis_sha256=sha256(DEFAULT_CONFIG.read_bytes()).hexdigest())
    pilot = WallTrial(args.direction, True)
    if runner.scan["course"][pilot.outer] is None:
        try:
            pilot.steer(runner.scan)
        except TrialBlocked:
            if pilot.enclosing_frames != 1:
                raise
        result = runner.next_scan(time.monotonic() + .35, require_clear=False,
                                  parked_reference=(home, initial["count"]))
        if result is None:
            raise TrialBlocked("No second scan to confirm the departure turn")
        points, confirmation, _ = result
        if not stationary(confirmation) or confirmation["count"] != initial["count"]:
            raise TrialBlocked("The chassis moved while confirming the departure")
        steer, _ = pilot.steer(runner.scan)
        arc = runner.radii[0 if steer < 0 else 1] * math.pi / (2 * abs(steer)) if steer else math.inf
        if not math.isfinite(arc) or not runner.feasible(points, arc + stopping_distance(FORWARD_RATE), steer,
                                                       margin=LIVE_CLEARANCE_MM):
            raise TrialBlocked("No verified forward turn from the parked position")
    desired, _ = pilot.steer(runner.scan)
    calibration = None
    if args.benchmark == "rolling" and (args.speed_calibration or DEFAULT_CALIBRATION.is_file()):
        source = args.speed_calibration or DEFAULT_CALIBRATION
        stored = benchmark.directory / "speed-calibration.json"
        data = source.read_bytes()
        stored.write_bytes(data)
        benchmark.metadata["speed_calibration_sha256"] = sha256(data).hexdigest()
        calibration = SpeedCalibration.load(stored, DEFAULT_CONFIG, runner.max_rate)
    local_drive(runner, points, desired, state, time.monotonic() + .13, calibration)
    if not args.execute:
        benchmark.finish("verified_departure", parked=True, laps=0)
        return 0

    preview = Preview(slam, laps, args.benchmark)
    status, reason = "blocked", "The lap time limit expired"
    runner.lock()
    previous_ns = runner.scan.get("scan_monotonic_ns") or time.monotonic_ns()
    last_crossing = None
    parked = False
    try:
        current = runner.state()
        if not stationary(current) or current["count"] != initial["count"]:
            raise TrialBlocked("The chassis moved after the departure check")
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            result = runner.next_scan(min(deadline, time.monotonic() + .24))
            if result is None:
                raise TrialBlocked("Fresh LiDAR sweeps timed out")
            points, state, valid = result
            pose = runner.pose
            stamp = runner.scan.get("scan_monotonic_ns") or time.monotonic_ns()
            if last_crossing is not None and state["target_encoder_rate"] == 0:
                raise TrialBlocked("The chassis stopped before the last lap")
            crossing = laps.observe(pose)
            if crossing is not None and last_crossing is not None and previous_ns < stamp:
                match = start_registration.locate(points, pose)
                if match is not None and laps.at_home(match[0]):
                    crossing_ns = previous_ns + round(crossing * (stamp - previous_ns))
                    duration = round((crossing_ns - last_crossing) / 1e6, 3)
                    laps.times.append(duration)
                    laps.turned -= math.tau
                    last_crossing = crossing_ns
                    benchmark.emit("lap", lap=len(laps.times), lap_ms=duration, crossing_monotonic_ns=crossing_ns)
                    if len(laps.times) == laps.target:
                        status, reason = "lap_completed", None
                        break
            previous_ns = stamp
            if slam.fuse(pose, points):
                runner.grid, runner.registration = slam.grid, slam.registration
                preview.update_grid()
            desired, end_of_corner = pilot.steer(runner.scan)
            if end_of_corner == "corner_completed":
                pilot = WallTrial(args.direction, True)
                desired, _ = pilot.steer(runner.scan)
            slow = pilot.phase == "turn"
            if calibration is not None:
                calibration.check_chassis()
                stop_approach = math.hypot(pose.x - home.x, pose.y - home.y) < calibration.bands[-1].preview + 150
                slow |= len(laps.times) == laps.target - 1 and laps.turned > 5 and stop_approach
            started = time.monotonic_ns()
            steer, rate, travel = local_drive(runner, points, desired, state, valid, calibration, slow=slow)
            benchmark.emit("planning_result", source="rolling", submitted_ns=started, steer=steer, travel_mm=travel)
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
            runner.halt(hold_steering=True)
            _, state = runner.settle(require_clear=False)
            parked = stationary(state)
        except (TrialBlocked, OSError, ValueError) as error:
            status, reason = "blocked", str(error)
        finally:
            runner.release()
    if status == "lap_completed" and (not parked or not laps.at_home(runner.pose)):
        status, reason = "blocked", "The chassis did not stop in the start area"
    slam.evidence.save(benchmark.map, laps, runner.pose, status)
    if parked:
        slam.evidence.save(args.map, laps, runner.pose, status)
    report = benchmark.finish(status, parked=parked, laps=len(laps.times), reason=reason,
                              stops={"planned": 0, "protection": int(status == "blocked")})
    preview.benchmark.update(metrics=report["metrics"], recording_complete=report["recording_complete"])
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
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--benchmark", choices=MODES, default="fixed")
    parser.add_argument("--benchmark-directory", type=Path, default=BENCHMARK_DIRECTORY)
    parser.add_argument("--speed-calibration", type=Path)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path, help="Save the replayed map")
    args = parser.parse_args()
    if args.replay is not None:
        return replay(args.replay, args.output)
    if args.laps < 1 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("A run needs a positive lap count and time limit")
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
