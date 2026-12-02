"""Write a self-contained LiDAR run and derive its metrics from the recorded events."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
from statistics import mean, median
from tempfile import mkdtemp
from threading import Thread
import time

from course_speed import COUNTS_PER_MM


BENCHMARK_DIRECTORY = Path("/var/lib/pi-tractor/course/runs")
MODES = ("fixed", "rolling")
SOFTWARE_FILES = ("course_benchmark.py", "course_map.py", "course_speed.py",
                  "course_trial.py", "lidar_nav.py", "mapped_course.py", "bev_segmentation.py")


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


def evaluate(events):
    measure = {name: [] for name in ("scan_period_ms", "scan_age_at_read_ms", "registration_ms",
                                    "registration_residual_mm", "lateral_error_mm", "heading_error_deg",
                                    "speed_error_cnt_s", "command_period_ms", "sweep_to_command_ms",
                                    "command_to_ack_ms", "sweep_to_steer_write_ms", "sweep_to_motor_write_ms",
                                    "planning_result_ms", "rolling_plan_ms", "zero_ack_to_park_confirmation_ms",
                                    "zero_ack_to_stop_mm")}
    last_scan, last_command, brake, first_command, finish_confirmation = None, None, None, None, None
    scans = {}
    rejected = 0
    lap_times = []
    encoder = EncoderCalibration()
    for row in events:
        event = row["event"]
        if event == "scan":
            frame = row["frame"]
            encoder.observe(frame, row.get("chassis", {}), row.get("previous_steer"))
            sequence, published = frame["sequence"], frame.get("scan_monotonic_ns")
            if last_scan is not None and sequence == last_scan[0] + 1:
                measure["scan_period_ms"].append(elapsed_ms(last_scan[1], published))
            last_scan = sequence, published
            scans[sequence] = published
            measure["scan_age_at_read_ms"].append(elapsed_ms(published, row["observed_ns"]))
            measure["registration_ms"].append(elapsed_ms(row["registration_started_ns"], row["registration_finished_ns"]))
            measure["registration_residual_mm"].append(row["registration_residual_mm"])
            rejected += int(row["pose"] is None)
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
        elif event == "finish_confirmation" and finish_confirmation is None:
            finish_confirmation = row["monotonic_ns"]
    return {"sampled_scans": len(scans), "rejected_registrations": rejected,
            "lap_times_ms": lap_times,
            "encoder_calibration": encoder.report(),
            "first_command_to_finish_confirmation_ms": elapsed_ms(first_command, finish_confirmation),
            "metrics": {name: quantiles(values) for name, values in measure.items()}}


def read_events(path: Path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def compare(baseline: dict, candidate: dict) -> dict:
    pair = (baseline, candidate)
    start, following = baseline.get("start_pose"), candidate.get("start_pose")
    aligned = (start is not None and following is not None and math.dist(start[:2], following[:2]) <= 25
               and abs(math.remainder(start[2] - following[2], math.tau)) <= math.radians(2.5))
    comparable = (all(run.get("source") == "field" and run.get("recording_complete") for run in pair)
                  and aligned
                  and all(baseline.get(key) and baseline[key] == candidate.get(key)
                          for key in ("map_sha256", "chassis_sha256", "direction", "target_laps")))
    timing = [run.get("lap_times_ms", []) for run in pair]
    complete = [run.get("status") == "lap_completed" and bool(run.get("parked"))
                and len(times) >= 3 and len(times) == run.get("target_laps")
                for run, times in zip(pair, timing)]
    return {"baseline": baseline.get("run_id"), "candidate": candidate.get("run_id"),
            "comparable": bool(comparable), "start_aligned": aligned, "completed": complete,
            "lap_times_ms": timing, "stops": [run.get("stops") for run in pair],
            "candidate_minus_baseline_ms": round(sum(timing[1]) - sum(timing[0]), 3)
            if comparable and all(complete) else None}


class CourseBenchmark:
    def __init__(self, root: Path, source: Path, mode: str, *, execute: bool):
        root.mkdir(parents=True, exist_ok=True)
        self.directory = Path(mkdtemp(prefix=f"{mode}-", dir=root))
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
            (self.directory / "input-map.npz").write_bytes(data)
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
    parser.add_argument("--compare", type=Path, metavar="RUN", help="Compare two runs from the same saved map")
    args = parser.parse_args()
    if args.compare is None:
        output = evaluate(read_events(args.run / "trace.jsonl"))
    else:
        baseline = json.loads((args.run / "summary.json").read_text(encoding="utf-8"))
        candidate = json.loads((args.compare / "summary.json").read_text(encoding="utf-8"))
        output = compare(baseline, candidate)
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
