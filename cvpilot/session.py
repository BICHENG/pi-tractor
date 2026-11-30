"""Lossless camera inputs and decisions from the same loop used on the car."""

import hashlib
import json
import math
import time
from dataclasses import asdict
from pathlib import Path
from queue import Full, Queue
from threading import Thread

import cv2
import numpy as np


RUNTIME_VERSIONS = {"opencv": cv2.__version__, "numpy": np.__version__}


def write_json(path: Path, value: dict) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def source_hashes() -> dict[str, str]:
    parent = Path(__file__).parent
    return {name: hashlib.sha256((parent / name).read_bytes()).hexdigest()
            for name in ("bev_segmentation.py", "processor.py")}


def decision_payload(result) -> dict:
    return {
        "actions": [asdict(action) for action in result.actions],
        "pilot_mode": result.pilot_mode,
        "profile": result.profile,
        "manual_target_cnt_s": result.manual_target_cnt_s,
        "drive_state": result.drive_state,
        "throttle": result.throttle,
        "obstacle_risk": result.obstacle_risk,
        "obstacle_hits": result.obstacle_hits,
        "accepted": result.accepted,
    }


def publication_to_output_ms(frame, feedback, finished_ns: int) -> float | None:
    if not feedback or feedback.get("status") != "ok" or not feedback.get("control_owner"):
        return None
    applied = feedback.get("drive_applied_monotonic_ns")
    if type(applied) is not int or feedback.get("drive_applied_output") not in {"steer", "motor", "stop"}:
        return None
    age = frame.observed_at_ns - frame.published_at_ns
    if age < 0 or not frame.observed_mono_ns <= applied <= finished_ns:
        return None
    return (applied - frame.observed_mono_ns + age) / 1_000_000


class SessionRecorder:
    def __init__(self, directory: Path, config: dict, profile: str):
        self.directory = directory
        self.directory.mkdir(parents=True, exist_ok=False)
        write_json(directory / "session.json", {
            "format": 1,
            "started_unix_ns": time.time_ns(),
            "source_sha256": source_hashes(),
            "runtime_versions": RUNTIME_VERSIONS,
            "initial_profile": profile,
            "initial_config": config,
        })
        self.config = config
        self.jobs = Queue(maxsize=8)
        self.seen_frames = self.dropped = self.frames = self.records = 0
        self.latencies_ms: list[float] = []
        self.error: str | None = None
        self.started = time.monotonic_ns()
        self.cpu_started = time.process_time_ns()
        self.worker = Thread(target=self._write, name="cvpilot-recorder", daemon=True)
        self.worker.start()

    def _enqueue(self, *job) -> bool:
        if self.error is None:
            try:
                self.jobs.put_nowait(job)
                return True
            except Full:
                pass
        self.dropped += 1
        return False

    def record_frame(self, frame, result) -> None:
        self.seen_frames += 1
        config = result.config if result.config is not self.config else None
        if self._enqueue("frame", frame, result, config, time.monotonic_ns()) and config is not None:
            self.config = config

    def record_event(self, event: str, now: float) -> None:
        self._enqueue("event", event, now)

    def _write(self) -> None:
        try:
            with (self.directory / "trace.jsonl").open("x", encoding="utf-8", buffering=1) as trace:
                while (job := self.jobs.get()) is not None:
                    kind, *data = job
                    if kind == "frame":
                        frame, result, config, finished_ns = data
                        name = f"{self.frames:06d}.png"
                        ok, encoded = cv2.imencode(".png", frame.image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                        if not ok:
                            raise OSError(f"could not encode {name}")
                        (self.directory / name).write_bytes(encoded)
                        latency = None
                        if result.accepted and result.actions and not result.actions[-1].expired:
                            latency = publication_to_output_ms(frame, result.feedback, finished_ns)
                        row = {
                            "image_index": self.frames, "generation": frame.generation, "sequence": frame.sequence,
                            "published_unix_ns": frame.published_at_ns, "observed_unix_ns": frame.observed_at_ns,
                            "observed_monotonic_ns": frame.observed_mono_ns, "decided_monotonic_s": result.now,
                            "frame_deadline_monotonic_s": frame.valid_until,
                            "recorded_monotonic_ns": finished_ns, "decision": decision_payload(result),
                            "chassis_feedback": result.feedback, "publication_to_output_ms": latency,
                        }
                        if config is not None:
                            row["config"] = config
                    else:
                        event, now = data
                        row = {"event": event, "monotonic_s": now}
                    trace.write(json.dumps(row, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n")
                    if kind == "frame":
                        self.frames += 1
                        if latency is not None:
                            self.latencies_ms.append(latency)
                    self.records += 1
        except (OSError, ValueError, TypeError, cv2.error) as exc:
            self.error = str(exc)

    def close(self) -> dict:
        while self.worker.is_alive():
            try:
                self.jobs.put(None, timeout=0.1)
                break
            except Full:
                pass
        self.worker.join()
        times = sorted(self.latencies_ms)
        cpu_ms = (time.process_time_ns() - self.cpu_started) / 1_000_000
        summary = {
            "seen_frames": self.seen_frames,
            "stored_frames": self.frames,
            "stored_records": self.records,
            "dropped_records": self.dropped,
            "write_error": self.error,
            "wall_seconds": (time.monotonic_ns() - self.started) / 1_000_000_000,
            "recording_process_cpu_ms_per_seen_frame": cpu_ms / self.seen_frames if self.seen_frames else None,
            "publication_to_output_samples": len(times),
            "publication_to_output_p95_ms": times[math.ceil(0.95 * len(times)) - 1] if times else None,
        }
        write_json(self.directory / "summary.json", summary)
        return summary


class ReplayVehicle:
    """Compute the live target without opening a chassis connection."""

    def __init__(self, driver):
        self.driver = driver
        self.state: dict = {}
        self.current_steer = self.current_speed = 0.0

    def apply_config(self, config: dict) -> None:
        self.driver.apply_config(config)
        self.config = self.driver.config
        self.target_speed = self.driver.target_speed

    def set_control(self, steer: float, speed: float, *, valid_until=None):
        action = self.driver.target_action(steer, speed)
        self.current_steer, self.current_speed = action.steering, action.speed_percent
        return action

    def stop(self) -> None:
        pass


def replay_session(directory: Path, pilot) -> dict:
    meta = json.loads((directory / "session.json").read_text(encoding="utf-8"))
    if meta.get("format") != 1:
        raise ValueError("unsupported session format")
    pilot.io = ReplayVehicle(pilot.io)
    pilot.apply_config(meta["initial_config"])
    pilot.set_profile(meta["initial_profile"])
    events = {"reset_drive": pilot.reset_drive, "stale_stop": pilot.stop_for_stale_frame}
    frames = decisions = rejected = mismatched = records = 0
    first_mismatch = None
    with (directory / "trace.jsonl").open(encoding="utf-8") as trace:
        for line in trace:
            records += 1
            row = json.loads(line)
            if "event" in row:
                events[row["event"]](now=row["monotonic_s"])
                continue
            if row["image_index"] != frames:
                raise ValueError(f"frame out of sequence at trace entry {records}")
            path = directory / f"{frames:06d}.png"
            image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"missing or unreadable image {frames:06d}.png")
            frames += 1
            if "config" in row:
                pilot.apply_config(row["config"])
            expected = row["decision"]
            pilot.set_profile(expected["profile"])
            pilot.pilot_mode = expected["pilot_mode"]
            pilot.manual_target_cnt_s = expected["manual_target_cnt_s"]
            if not expected["accepted"]:
                rejected += 1
                continue
            actual = decision_payload(pilot.step(image, now=row["decided_monotonic_s"]))
            decisions += 1
            if actual != expected:
                mismatched += 1
                if first_mismatch is None:
                    first_mismatch = {"image_index": frames - 1, "expected": expected, "actual": actual}
    summary_path = directory / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else {}
    complete = (summary.get("stored_frames") == frames == summary.get("seen_frames")
                and summary.get("stored_records") == records
                and summary.get("dropped_records") == 0 and not summary.get("write_error"))
    return {
        "ok": complete and decisions > 0 and mismatched == 0,
        "complete": complete,
        "same_source": source_hashes() == meta["source_sha256"],
        "same_runtime_versions": RUNTIME_VERSIONS == meta.get("runtime_versions"),
        "decisions": decisions,
        "rejected_frames": rejected,
        "mismatches": mismatched,
        "first_mismatch": first_mismatch,
    }
