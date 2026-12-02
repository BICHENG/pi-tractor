"""Write a self-contained LiDAR run and derive its metrics from the recorded events."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
from tempfile import mkdtemp
from threading import Thread
import time

import numpy as np

from course_speed import COUNTS_PER_MM


BENCHMARK_DIRECTORY = Path("/var/lib/pi-tractor/course/runs")
MODES = ("segmented", "rolling")
SOFTWARE_FILES = ("course_benchmark.py", "course_map.py", "course_route.py", "course_speed.py",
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
    for row in events:
        event = row["event"]
        if event == "scan":
            frame = row["frame"]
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
        elif event == "finish_confirmation" and finish_confirmation is None:
            finish_confirmation = row["monotonic_ns"]
    return {"sampled_scans": len(scans), "rejected_registrations": rejected,
            "first_command_to_finish_confirmation_ms": elapsed_ms(first_command, finish_confirmation),
            "metrics": {name: quantiles(values) for name, values in measure.items()}}


def read_events(path: Path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def record_plan(emit, *, source, grid, start, gates, index, radii, points, deadline, gate_count, submitted_ns):
    emit("planning_request", source=source, grid=grid, start=[start.x, start.y, start.yaw],
         gates=[[gate.pose.x, gate.pose.y, gate.pose.yaw, gate.finish] for gate in gates],
         gate=index, radii=radii, points=points, deadline_ns=round(deadline * 1_000_000_000),
         gate_count=gate_count, submitted_ns=submitted_ns)


def tune_planner(directories):
    """Rank the existing planner's window widths on the same recorded requests."""
    from course_map import Map, Pose
    from course_route import CourseGate
    from course_trial import TrialBlocked
    from lidar_nav import COURSE_PLAN_WINDOW_S, STARTING_GATES, plan_course_window

    caches, cases = {}, []
    for directory in directories:
        report = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
        if not report.get("recording_complete"):
            raise ValueError(f"The planning record is incomplete: {directory}")
        for row in read_events(directory / "trace.jsonl"):
            if row["event"] != "planning_request" or "grid_file" not in row:
                continue
            path = (directory / row["grid_file"]).resolve()
            if path.parent != directory.resolve() or not path.name.startswith("grid-") or path.suffix != ".npz":
                raise ValueError("Invalid recorded grid file")
            if path not in caches:
                with np.load(path, allow_pickle=False) as cells:
                    caches[path] = Map(cells["free"], cells["occupied"], tuple(cells["origin"]),
                                       margin=float(cells["margin"]), body=tuple(cells["body"]))
            gates = tuple(CourseGate(Pose(x, y, yaw), finish) for x, y, yaw, finish in row["gates"])
            budget = min(COURSE_PLAN_WINDOW_S, (row["deadline_ns"] - row["submitted_ns"]) / 1e9)
            cases.append((caches[path], Pose(*row["start"]), gates, row["gate"], tuple(row["radii"]),
                          np.asarray(row["points"], dtype=float).reshape(-1, 2), budget, row["gate_count"]))
    if not cases:
        raise ValueError("The run directories contain no recorded planning requests")

    trials, advances = [], []
    for width in (None, *range(1, STARTING_GATES + 1)):
        covered, durations = [], []
        for grid, pose, gates, gate, radii, points, budget, recorded_width in cases:
            start = time.monotonic()
            try:
                window = plan_course_window(grid, pose, gates, gate, radii, points, start + budget,
                                            gate_count=recorded_width if width is None else width)
            except TrialBlocked:
                covered.append(0)
            else:
                covered.append(window.next_gate - gate)
            durations.append(1000 * (time.monotonic() - start))
        advances.append(covered)
        trials.append({"gate_count": width, "verified_cases": sum(value > 0 for value in covered),
                       "verified_gates": sum(covered),
                       "planning_ms": quantiles(durations)})
    baseline, *candidates = trials
    for row, covered in zip(candidates, advances[1:]):
        row["preserves_baseline_cases"] = all(value >= before for before, value in zip(advances[0], covered))
    ranked = sorted(candidates, key=lambda row: (-row["verified_cases"], -row["verified_gates"], row["planning_ms"]["p95"]))
    winner = next((row for row in ranked if row["preserves_baseline_cases"]
                   and row["verified_gates"] > baseline["verified_gates"]), None)
    return {"source": "planning_replay", "cases": len(cases), "baseline": baseline, "candidates": ranked,
            "candidate_gate_count": winner["gate_count"] if winner is not None else None}


def compare(baseline: dict, candidate: dict) -> dict:
    pair = (baseline, candidate)
    start, following = baseline.get("start_pose"), candidate.get("start_pose")
    aligned = (start is not None and following is not None and math.dist(start[:2], following[:2]) <= 25
               and abs(math.remainder(start[2] - following[2], math.tau)) <= math.radians(2.5))
    comparable = (all(run.get("source") == "field" and run.get("recording_complete") for run in pair)
                  and aligned
                  and all(baseline.get(key) and baseline[key] == candidate.get(key)
                          for key in ("course_sha256", "map_evidence_sha256", "chassis_sha256")))
    complete = [run.get("status") == "lap_completed" and bool(run.get("parked")) for run in pair]
    timing = [run.get("first_command_to_finish_confirmation_ms") for run in pair]
    return {"baseline": baseline.get("run_id"), "candidate": candidate.get("run_id"),
            "comparable": bool(comparable), "start_aligned": aligned, "completed": complete,
            "finish_confirmation_ms": timing, "stops": [run.get("stops") for run in pair],
            "candidate_minus_baseline_finish_confirmation_ms": round(timing[1] - timing[0], 3)
            if comparable and all(complete) and all(value is not None for value in timing) else None}


class CourseBenchmark:
    def __init__(self, root: Path, source: Path, mode: str, *, execute: bool):
        root.mkdir(parents=True, exist_ok=True)
        self.directory = Path(mkdtemp(prefix=f"{mode}-", dir=root))
        self.map = self.directory / "map.npz"
        self.trace = self.directory / "trace.jsonl"
        self.metadata = {"format": 1, "run_id": self.directory.name, "mode": mode,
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
                    if row["event"] == "planning_request":
                        grid = row.pop("grid")
                        signature = sha256(grid.free.tobytes())
                        signature.update(grid.occupied.tobytes())
                        signature.update(repr((grid.free.shape, grid.origin, grid.margin, grid.body)).encode())
                        grid_file = f"grid-{signature.hexdigest()}.npz"
                        path = self.directory / grid_file
                        if not path.exists():
                            np.savez_compressed(path, free=grid.free, occupied=grid.occupied, origin=grid.origin,
                                                margin=grid.margin, body=grid.body)
                        row.update(grid_file=grid_file, points=row["points"].tolist())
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--compare", type=Path, metavar="CANDIDATE", help="Compare two archived field runs")
    mode.add_argument("--tune-planner", nargs="*", type=Path, metavar="RUN", help="Rank planner widths on recorded requests")
    args = parser.parse_args()
    if args.tune_planner is not None:
        output = tune_planner([args.run, *args.tune_planner])
    elif args.compare is None:
        output = evaluate(read_events(args.run / "trace.jsonl"))
    else:
        baseline = json.loads((args.run / "summary.json").read_text(encoding="utf-8"))
        candidate = json.loads((args.compare / "summary.json").read_text(encoding="utf-8"))
        output = compare(baseline, candidate)
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
