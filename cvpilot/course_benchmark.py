"""Write a self-contained LiDAR run and derive its metrics from the recorded events."""

from __future__ import annotations

import argparse
from bisect import bisect_left
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
from statistics import mean, median
from tempfile import NamedTemporaryFile, mkdtemp
from threading import Thread
import time

from course_speed import COUNTS_PER_MM, HIGH_RATE


BENCHMARK_DIRECTORY = Path("/var/lib/pi-tractor/course/runs")
MODES = ("fixed", "rolling")
SOFTWARE_FILES = ("course_benchmark.py", "course_map.py", "course_obstacles.py", "course_speed.py",
                  "course_trial.py", "lidar_nav.py", "mapped_course.py", "bev_segmentation.py")
SPEED_TOLERANCE = .15


def quantiles(values):
    rows = sorted(value for value in values if value is not None and math.isfinite(value))
    if not rows:
        return {"samples": 0, "p50": None, "p95": None, "max": None}
    return {"samples": len(rows), "p50": round(rows[math.ceil(.50 * len(rows)) - 1], 3),
            "p95": round(rows[math.ceil(.95 * len(rows)) - 1], 3), "max": round(rows[-1], 3)}


def elapsed_ms(start_ns, end_ns):
    if type(start_ns) is int and type(end_ns) is int and 0 < start_ns <= end_ns:
        return (end_ns - start_ns) / 1_000_000
    return None


class EncoderCalibration:
    def __init__(self):
        self.straight = []
        self.samples = []

    def observe(self, frame, chassis, steer):
        rate = chassis.get("target_encoder_rate", 0)
        count = chassis.get("count")
        if steer is None or abs(steer) > .14 or abs(rate) < 300 or count is None:
            self.finish_straight()
            return
        fits = []
        for x0, y0, x1, y1 in (frame.get("course") or {}).get("segments", ()):
            dy = y1 - y0
            if abs(dy) < 350 or y0 * y1 > 0:
                continue
            slope = (x1 - x0) / dy
            distance = x0 - y0 * slope
            if abs(slope) < .23 and 220 <= distance <= 2400:
                fits.append((distance, slope))
        if not fits:
            self.finish_straight()
            return
        distance, slope = min(fits)
        sequence, direction = frame["sequence"], 1 if rate > 0 else -1
        if self.straight:
            last_seq, last_count, last_distance, _, last_direction = self.straight[-1]
            if (not 0 < sequence - last_seq <= 3 or direction != last_direction
                    or (count - last_count) * direction < 0 or abs(distance - last_distance) > 55
                    or abs(slope - self.straight[0][3]) > .07):
                self.finish_straight()
        self.straight.append((sequence, count, distance, slope, direction))

    def finish_straight(self):
        rows, self.straight = self.straight, []
        if len(rows) < 12 or abs(rows[0][2] - rows[-1][2]) < 220:
            return
        counts, ranges = zip(*((row[1], row[2]) for row in rows))
        x0, y0 = mean(counts), mean(ranges)
        variance = sum((x - x0)**2 for x in counts)
        if not variance:
            return
        slope = sum((x - x0) * (y - y0) for x, y in zip(counts, ranges)) / variance
        error = median(abs(y - y0 - slope * (x - x0)) for x, y in zip(counts, ranges))
        if -1/3 <= slope <= -1/7 and error <= 12:
            self.samples.append({"counts_per_mm": round(-1/slope, 4),
                                 "wall_travel_mm": round(abs(ranges[0] - ranges[-1])),
                                 "median_residual_mm": round(error, 2)})

    def report(self):
        self.finish_straight()
        values = [row["counts_per_mm"] for row in self.samples]
        estimate = median(values) if values else None
        spread = (max(values) - min(values)) / estimate if values else None
        return {"counts_per_mm": estimate, "verified": len(values) >= 3 and spread <= .05,
                "samples": self.samples}


class CornerResponse:
    def __init__(self):
        self.previous = None
        self.turn = None
        self.steps = []
        self.windows = []

    def observe(self, row):
        previous, self.previous = self.previous, row
        steer = row.get("previous_steer") or 0
        state = row.get("chassis", {})
        rate = state.get("target_encoder_rate") or 0
        measured = state.get("measured_encoder_rate")
        count = state.get("count")
        prior_count = previous.get("chassis", {}).get("count") if previous is not None else None
        if (previous is None or rate <= 0 or abs(steer) < .65 or measured is None
                or type(count) is not int or type(prior_count) is not int
                or row["frame"]["sequence"] != previous["frame"]["sequence"] + 1
                or any(sample.get("pose") is None or sample.get("registration_residual_mm") is None
                       or sample["registration_residual_mm"] > 25 for sample in (previous, row))):
            self.finish_window()
            return
        travel = (count - prior_count) / COUNTS_PER_MM
        if not 0 < travel < 120:
            self.finish_window()
            return
        from course_map import TURN_RADII, yaw_delta

        direction = 1 if steer < 0 else -1
        turn = rate, direction
        if turn != self.turn:
            self.finish_window()
            self.turn = turn
        expected = travel * abs(steer) / TURN_RADII[0 if direction > 0 else 1]
        observed = direction * yaw_delta(row["pose"][2], previous["pose"][2])
        self.steps.append((expected, observed, measured))

    def finish_window(self):
        expected = sum(step[0] for step in self.steps)
        if len(self.steps) >= 3 and expected >= .22:
            observed = sum(step[1] for step in self.steps)
            rate, direction = self.turn
            self.windows.append({"target_cnt_s": rate, "direction": "left" if direction > 0 else "right",
                                 "observed_cnt_s": median(step[2] for step in self.steps),
                                 "expected_turn_deg": round(math.degrees(expected), 2),
                                 "lidar_turn_deg": round(math.degrees(observed), 2),
                                 "turn_ratio": round(observed / expected, 3)})
        self.steps.clear()
        self.turn = None


def evaluate(events):
    measure = {name: [] for name in ("scan_period_ms", "scan_age_at_read_ms", "registration_ms",
                                    "registration_residual_mm", "lateral_error_mm", "heading_error_deg",
                                    "speed_error_cnt_s", "steering_readback_error_pct", "command_period_ms", "sweep_to_command_ms",
                                    "command_to_ack_ms", "sweep_to_steer_write_ms", "sweep_to_motor_write_ms",
                                    "planning_result_ms", "rolling_plan_ms", "zero_ack_to_park_confirmation_ms",
                                    "zero_ack_to_stop_mm")}
    last_scan, last_command, brake, first_command, finish_confirmation = None, None, None, None, None
    scans = {}
    rejected = 0
    lap_times = []
    lap_crossings = []
    count_times, counts = [], []
    encoder = EncoderCalibration()
    corner = CornerResponse()
    for row in events:
        event = row["event"]
        if event == "scan":
            frame = row["frame"]
            encoder.observe(frame, row.get("chassis", {}), row.get("previous_steer"))
            corner.observe(row)
            sequence, published = frame["sequence"], frame.get("scan_monotonic_ns")
            if last_scan is not None and sequence == last_scan[0] + 1:
                measure["scan_period_ms"].append(elapsed_ms(last_scan[1], published))
            last_scan = sequence, published
            scans[sequence] = published
            measure["scan_age_at_read_ms"].append(elapsed_ms(published, row["observed_ns"]))
            measure["registration_ms"].append(elapsed_ms(row["registration_started_ns"], row["registration_finished_ns"]))
            measure["registration_residual_mm"].append(row["registration_residual_mm"])
            rejected += int(row["pose"] is None)
            count = row.get("chassis", {}).get("count")
            if type(count) is int:
                count_times.append(row["observed_ns"])
                counts.append(count)
        elif event == "command":
            sent, ack = row["sent_ns"], row["ack_ns"]
            if last_command is not None:
                measure["command_period_ms"].append(elapsed_ms(last_command, sent))
            last_command = sent
            if first_command is None and row["accepted"] and row["target_cnt_s"] > 0:
                first_command = sent
            published = scans.get(row["sequence"])
            measure["sweep_to_command_ms"].append(elapsed_ms(published, sent))
            measure["command_to_ack_ms"].append(elapsed_ms(sent, ack))
            feedback = row["feedback"] or {}
            request, steering = row.get("request_steer"), feedback.get("steering")
            if row["accepted"] and isinstance(request, (int, float)) and isinstance(steering, (int, float)):
                measure["steering_readback_error_pct"].append(100 * abs(request - steering))
            applied = feedback.get("drive_applied_monotonic_ns")
            output = feedback.get("drive_applied_output")
            if output in ("steer", "motor") and elapsed_ms(sent, applied) is not None and elapsed_ms(applied, ack) is not None:
                measure[f"sweep_to_{output}_write_ms"].append(elapsed_ms(published, applied))
        elif event == "tracking":
            for field in ("lateral_error_mm", "heading_error_deg", "speed_error_cnt_s"):
                measure[field].append(row[field])
        elif event == "brake":
            brake, last_command = row, None
        elif event == "parked" and brake is not None:
            measure["zero_ack_to_park_confirmation_ms"].append(elapsed_ms(brake["ack_ns"], row["monotonic_ns"]))
            if type(row["count"]) is int and type(brake["count"]) is int:
                measure["zero_ack_to_stop_mm"].append(abs(row["count"] - brake["count"]) / COUNTS_PER_MM)
            brake = None
        elif event == "planning_result":
            elapsed = elapsed_ms(row["submitted_ns"], row["monotonic_ns"])
            measure["planning_result_ms"].append(elapsed)
            if row.get("source") == "rolling":
                measure["rolling_plan_ms"].append(elapsed)
        elif event == "lap":
            lap_times.append(row["lap_ms"])
            lap_crossings.append(row.get("crossing_monotonic_ns"))
        elif event == "finish_confirmation" and finish_confirmation is None:
            finish_confirmation = row["monotonic_ns"]
    corner.finish_window()

    def count_at(stamp):
        index = bisect_left(count_times, stamp)
        if index < len(count_times) and count_times[index] == stamp:
            return counts[index]
        if 0 < index < len(count_times):
            fraction = (stamp - count_times[index-1]) / (count_times[index] - count_times[index-1])
            return counts[index-1] + fraction * (counts[index] - counts[index-1])
        return None

    lap_rates = []
    for duration, stamp in zip(lap_times, lap_crossings):
        if not stamp or duration <= 0:
            lap_rates.append(None)
            continue
        before, after = count_at(stamp - round(duration * 1e6)), count_at(stamp)
        lap_rates.append(round((after - before) * 1000 / duration, 1) if before is not None and after is not None else None)
    return {"sampled_scans": len(scans), "rejected_registrations": rejected,
            "lap_times_ms": lap_times, "lap_average_cnt_s": lap_rates,
            "encoder_calibration": encoder.report(),
            "corner_response": corner.windows,
            "first_command_to_finish_confirmation_ms": elapsed_ms(first_command, finish_confirmation),
            "metrics": {name: quantiles(values) for name, values in measure.items()}}


def read_events(path: Path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def compare(baseline: dict, candidate: dict) -> dict:
    pair = (baseline, candidate)
    start, following = baseline.get("start_pose"), candidate.get("start_pose")
    distance, heading = math.inf, math.inf
    if start is not None and following is not None:
        distance = math.dist(start[:2], following[:2])
        heading = math.degrees(abs(math.remainder(start[2] - following[2], math.tau)))
    aligned = distance <= 25 and heading <= 2.5
    comparable = (all(run.get("source") == "field" and run.get("recording_complete") for run in pair)
                  and aligned
                  and all(baseline.get(key) and baseline[key] == candidate.get(key)
                          for key in ("map_sha256", "chassis_sha256", "direction", "target_laps")))
    timing = [run.get("lap_times_ms", []) for run in pair]
    complete = [run.get("status") == "lap_completed" and bool(run.get("parked"))
                and len(times) >= 3 and len(times) == run.get("target_laps")
                for run, times in zip(pair, timing)]
    delta = round(sum(timing[1]) - sum(timing[0]), 3) if comparable and all(complete) else None
    return {"baseline": baseline.get("run_id"), "candidate": candidate.get("run_id"),
            "comparable": bool(comparable), "start_aligned": aligned, "completed": complete,
            "start_offset_mm": round(distance, 1) if math.isfinite(distance) else None,
            "start_heading_delta_deg": round(heading, 2) if math.isfinite(heading) else None,
            "lap_times_ms": timing, "stops": [run.get("stops") for run in pair],
            "candidate_minus_baseline_ms": delta, "candidate_faster": delta is not None and delta < 0}


def run_summary(directory: Path) -> dict:
    return json.loads((directory / "summary.json").read_text(encoding="utf-8"))


def follows_target(rate, target):
    return abs(rate - target) <= SPEED_TOLERANCE * target


def propose_profile(directories: list[Path]) -> dict:
    from course_map import TURN_RADII
    from course_speed import curvature

    profile = {"chassis_sha256": None, "bands": []}
    targets = set()
    for directory in directories:
        summary = run_summary(directory)
        digest = summary.get("chassis_sha256")
        straight = summary.get("mode") == "speed-trial" and summary.get("status") == "speed_qualified"
        fixed_laps = summary.get("mode") == "fixed" and summary.get("status") == "lap_completed"
        if (summary.get("source") != "field" or not (straight or fixed_laps) or not summary.get("parked")
                or not summary.get("recording_complete") or not digest):
            raise ValueError(f"{directory} needs qualified straight travel or complete fixed-speed field laps")
        if profile["chassis_sha256"] not in (None, digest):
            raise ValueError("The field runs used different chassis settings")
        profile["chassis_sha256"] = digest
        events = list(read_events(directory / "trace.jsonl"))
        commands = [row for row in events if row["event"] == "command" and row["accepted"]]
        requests = {row["target_cnt_s"] for row in commands}
        if len(requests) != 1:
            raise ValueError(f"{directory} needs one fixed positive target")
        target, = requests
        allowed = (1000 < target <= 1500 or target == HIGH_RATE) if straight else 500 <= target <= 1000
        if not allowed or target in targets:
            raise ValueError(f"Invalid or duplicate fixed speed target {target}")
        targets.add(target)
        measured = [row["chassis"]["measured_encoder_rate"] for row in events if row["event"] == "scan"
                    and row.get("chassis", {}).get("target_encoder_rate") == target]
        coast = summary["metrics"]["zero_ack_to_stop_mm"]["max"]
        if not measured or not follows_target(median(measured), target) or coast is None:
            raise ValueError(f"{directory} lacks measured travel at target or a confirmed coast distance")
        turn = max(curvature(row["steer"], TURN_RADII) for row in commands)
        radius = round(1 / turn, 3) if turn else 2500
        if straight:
            radius = max(radius, summary["steering_min_radius_mm"])
        profile["bands"].append({"target_cnt_s": target, "peak_cnt_s": 100 * math.ceil((max(target, max(measured)) + 50) / 100),
                                 "coast_mm": 5 * math.ceil((coast + 5) / 5),
                                 "min_turn_radius_mm": radius,
                                 "field_run": summary["run_id"]})
    profile["bands"].sort(key=lambda row: row["target_cnt_s"])
    return profile


def write_profile(path: Path, content: bytes) -> None:
    with NamedTemporaryFile(dir=path.parent, delete=False) as temporary:
        name = Path(temporary.name)
        try:
            temporary.write(content)
            temporary.flush()
            os.fsync(temporary.fileno())
        except BaseException:
            temporary.close()
            name.unlink(missing_ok=True)
            raise
    try:
        os.replace(name, path)
    finally:
        name.unlink(missing_ok=True)


def measured_fitted_bands(trace: Path, targets: list[int]) -> set[int]:
    observed = {target: [] for target in targets}
    request = 0
    for row in read_events(trace):
        if row["event"] == "command" and row["accepted"]:
            request = row["target_cnt_s"]
            if request > targets[-1] + .5:
                return set()
        elif row["event"] == "brake":
            request = 0
        elif row["event"] == "scan" and request > 0 and row.get("pose") is not None:
            state = row.get("chassis", {})
            if state.get("target_encoder_rate") != request:
                continue
            band = targets[bisect_left(targets, request - .5)]
            speed = state.get("measured_encoder_rate")
            if follows_target(request, band) and isinstance(speed, (int, float)) and math.isfinite(speed):
                observed[band].append(speed)
    return {band for band, speeds in observed.items() if speeds and follows_target(median(speeds), band)}


def promote_profile(baseline: Path, candidate: Path, destination: Path) -> dict:
    reference, result = run_summary(baseline), run_summary(candidate)
    decision = compare(reference, result)
    decision["promoted"] = False
    if not decision["candidate_faster"] or result.get("mode") != "rolling":
        return decision
    line = result.get("line_sha256")
    if line != reference.get("line_sha256"):
        decision["reason"] = "Speed promotion requires the same fitted lap line"
        return decision
    if line and any(sha256((run / "line.npz").read_bytes()).hexdigest() != line for run in (baseline, candidate)):
        raise ValueError("The archived lap line has changed")
    content = (candidate / "speed-calibration.json").read_bytes()
    profile = json.loads(content)
    if (sha256(content).hexdigest() != result.get("speed_calibration_sha256")
            or profile["chassis_sha256"] != result.get("chassis_sha256")):
        raise ValueError("The candidate has no matching archived speed calibration")
    current = destination.read_bytes() if destination.exists() else None
    if current is not None and current != content and sha256(current).hexdigest() != reference.get("speed_calibration_sha256"):
        decision["reason"] = "The reference did not use the current profile"
        return decision
    if current is None and reference.get("mode") != "fixed":
        decision["reason"] = "The first profile needs a fixed-speed field reference"
        return decision

    bands = sorted({row["target_cnt_s"] for row in profile["bands"]})
    trace = candidate / "trace.jsonl"
    if line and bands:
        inherited = ({row["target_cnt_s"]: row for row in json.loads(current)["bands"]}
                     if current is not None and sha256(current).hexdigest() == reference.get("speed_calibration_sha256")
                     else {})
        required = {row["target_cnt_s"] for row in profile["bands"] if inherited.get(row["target_cnt_s"]) != row}
        used = measured_fitted_bands(trace, bands)
        decision["unverified_speed_bands"] = sorted(required - used)
        verified = bool(used) and required <= used
    else:
        used = {row["target_cnt_s"] for row in read_events(trace)
                if row["event"] == "command" and row["accepted"] and row["target_cnt_s"] > 0}
        verified = set(bands) == used
    if not bands or not verified:
        decision["reason"] = ("The field run did not verify measured wheel speed for the changed fitted speed bands"
                              if line else "The field run must exercise each proposed band")
        return decision
    if current is not None and current != content:
        write_profile(destination.with_name(destination.name + ".previous"), current)
    write_profile(destination, content)
    decision["promoted"] = True
    return decision


class CourseBenchmark:
    def __init__(self, root: Path, source: Path, mode: str, *, execute: bool):
        root.mkdir(parents=True, exist_ok=True)
        self.directory = Path(mkdtemp(prefix=f"{mode}-", dir=root))
        self.input_map = self.directory / "input-map.npz"
        self.map = self.directory / "map.npz"
        self.trace = self.directory / "trace.jsonl"
        self.metadata = {"format": 2, "run_id": self.directory.name, "mode": mode,
                         "source": "field" if execute else "preflight",
                         "started_unix_ns": time.time_ns(), "map_sha256": None,
                         "scan_clock": "board_monotonic_at_decode", "speed_calibration_sha256": None,
                         "source_sha256": {name: sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                           for name in SOFTWARE_FILES}}
        if source.is_file():
            data = source.read_bytes()
            self.input_map.write_bytes(data)
            self.map.write_bytes(data)
            self.metadata["map_sha256"] = sha256(data).hexdigest()
        (self.directory / "summary.json").write_text(json.dumps({**self.metadata, "status": "incomplete"}) + "\n",
                                                     encoding="utf-8")
        self.jobs = Queue(maxsize=128)
        self.dropped = 0
        self.error: str | None = None
        self.summary: dict | None = None
        self.worker = Thread(target=self._write, name="lidar-benchmark", daemon=True)
        self.worker.start()

    def emit(self, event: str, **data) -> None:
        if self.error is not None:
            self.dropped += 1
            return
        try:
            self.jobs.put_nowait({"event": event, "monotonic_ns": time.monotonic_ns(), **data})
        except Full:
            self.dropped += 1

    def _write(self) -> None:
        try:
            with self.trace.open("x", encoding="utf-8") as stream:
                while (row := self.jobs.get()) is not None:
                    stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        except (OSError, ValueError, TypeError) as error:
            self.error = str(error)

    def finish(self, status: str, **result) -> dict:
        if self.summary is not None:
            return self.summary
        while self.worker.is_alive():
            try:
                self.jobs.put(None, timeout=.1)
                break
            except Full:
                continue
        self.worker.join()
        try:
            metrics = evaluate(read_events(self.trace))
        except (OSError, ValueError) as error:
            self.error = self.error or str(error)
            metrics = evaluate(())
        self.summary = {**self.metadata, "status": status, **result, "dropped_records": self.dropped,
                        "write_error": self.error, "recording_complete": self.error is None and not self.dropped,
                        **metrics}
        temporary = self.directory / "summary.json.tmp"
        temporary.write_text(json.dumps(self.summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        os.replace(temporary, self.directory / "summary.json")
        return self.summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Recorded LiDAR run directory")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--compare", type=Path, metavar="RUN", help="Compare two runs from the same saved map")
    action.add_argument("--propose", type=Path, nargs="+", metavar="RUN",
                        help="Propose speed bands from fixed-speed field recordings")
    parser.add_argument("--promote", type=Path, metavar="PROFILE", help="Install the compared rolling profile if faster")
    args = parser.parse_args()
    if args.promote is not None and args.compare is None:
        parser.error("--promote requires --compare")
    if args.propose:
        output = propose_profile([args.run, *args.propose])
    elif args.promote is not None:
        output = promote_profile(args.run, args.compare, args.promote)
    elif args.compare is None:
        output = evaluate(read_events(args.run / "trace.jsonl"))
    else:
        output = compare(run_summary(args.run), run_summary(args.compare))
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
