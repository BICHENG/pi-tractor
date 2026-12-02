#!/usr/bin/env python3
import argparse
import base64
import configparser
import hashlib
import json
import math
import os
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import uuid
from collections.abc import Iterator
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any
from unittest.mock import patch


WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
DEFAULT_SOCKET = Path("/run/a733-chassis.sock")
DEFAULT_STATIC = Path("/root/webui")
DEFAULT_CONFIG = Path("/root/config/chassis.ini")
DEFAULT_CAMERA_ENV = Path("/etc/a733-camera.env")
DISCOVERY_ORIGIN = "https://bicheng.github.io"
STEERING_CENTER = ("pwm.steering", "center_us")
FIELD_CONTROL_PRIORITY = 50
STEERING_TEST_PRIORITY = 200
LIDAR_START = bytes.fromhex("54 a0 04 00 00 00 00 5e")
LIDAR_STOP = bytes.fromhex("54 a1 04 00 00 00 00 4a")
LIDAR_SPEED_3600 = bytes.fromhex("54 a2 04 10 0e 00 00 73")
LIDAR_HEADER = b"\x54\x2c"
LIDAR_MOUNT_INVERTED = True
LIDAR_PREVIEW_HEADER = struct.Struct("<4sQHHH")
LIDAR_PREVIEW_POINT = struct.Struct("<HH")
LIDAR_COURSE_PROTOCOL = "pi-tractor-course-v1"
LIDAR_MAP_FILES = (Path("/run/pi-tractor-lidar-map.json"), Path("/var/lib/pi-tractor/course/latest-map.json"))
LIDAR_LAP_ARGUMENTS = {
    "open": (),
    "obstacle": ("--obstacles", "--colored-obstacles"),
}
HTTP_REASONS = {
    200: "OK",
    204: "No Content",
    400: "Bad Request",
    403: "Forbidden",
    404: "Not Found",
    405: "Method Not Allowed",
}

CONFIG_WRITES: dict[tuple[str, str], dict[str, Any]] = {
    ("service", "hz"): {"type": "float", "min": 1, "max": 200, "apply": "reload_chassisd"},
    ("safety", "command_timeout_ms"): {"type": "int", "min": 50, "max": 10000, "apply": "reload_kernel"},
    ("safety", "control_timeout_ms"): {"type": "int", "min": 50, "max": 10000, "apply": "reload_chassisd"},
    STEERING_CENTER: {"type": "int", "min": 1, "max": 2**31 - 1, "apply": "reload_kernel"},
    ("pwm.steering", "steering_left_limit"): {"type": "float", "min": 0, "max": 1, "apply": "reload_kernel"},
    ("pwm.steering", "steering_right_limit"): {"type": "float", "min": 0, "max": 1, "apply": "reload_kernel"},
    ("pwm.steering", "steering_gamma"): {"type": "float", "min": 0.1, "max": 5, "apply": "reload_chassisd"},
    ("pwm.steering", "steering_direction_revert"): {"type": "bool", "apply": "reload_chassisd"},
    ("drive.pid", "feedforward_pwm"): {"type": "float", "min": 0, "max": 255, "apply": "reload_chassisd"},
    ("drive.pid", "kp"): {"type": "float", "min": 0, "max": 100, "apply": "reload_chassisd"},
    ("drive.pid", "ki"): {"type": "float", "min": 0, "max": 100, "apply": "reload_chassisd"},
    ("drive.pid", "kd"): {"type": "float", "min": 0, "max": 100, "apply": "reload_chassisd"},
    ("drive.pid", "forward_count_sign"): {"type": "sign", "apply": "reload_chassisd"},
    ("drive.pid", "reverse_count_sign"): {"type": "sign", "apply": "reload_chassisd"},
    ("drive.pid", "forward_deadband_pwm"): {"type": "int", "min": 0, "max": 255, "apply": "reload_chassisd"},
    ("drive.pid", "reverse_deadband_pwm"): {"type": "int", "min": 0, "max": 255, "apply": "reload_chassisd"},
    ("drive.pid", "max_pwm"): {"type": "int", "min": 1, "max": 255, "apply": "reload_chassisd"},
    ("odometry", "counts_per_mm"): {"type": "float", "min": 0, "max": 100000, "apply": "reload_chassisd"},
    ("aux", "button_pin"): {"type": "int", "min": 1, "max": 40, "apply": "reload_chassisd"},
    ("aux", "button_line"): {"type": "int", "min": 0, "max": 511, "apply": "reload_chassisd"},
    ("aux", "sensor_pin"): {"type": "int", "min": 1, "max": 40, "apply": "reload_chassisd"},
    ("aux", "sensor_line"): {"type": "int", "min": 0, "max": 511, "apply": "reload_chassisd"},
    ("aux", "button_debounce_ms"): {"type": "int", "min": 1, "max": 499, "apply": "reload_chassisd"},
    ("aux", "button_long_ms"): {"type": "int", "min": 500, "max": 10000, "apply": "reload_chassisd"},
    ("aux", "button_reset_ms"): {"type": "int", "min": 1001, "max": 30000, "apply": "reload_chassisd"},
    ("aux", "sensor_debounce_ms"): {"type": "int", "min": 1, "max": 10000, "apply": "reload_chassisd"},
    ("aux", "sensor_target_count"): {"type": "int", "min": 1, "max": 100000, "apply": "reload_chassisd"},
    ("aux", "sensor_stop_delay_ms"): {"type": "int", "min": 0, "max": 30000, "apply": "reload_chassisd"},
}

MOTION_KEYS = {"motor_pwm", "target_encoder_rate", "steering", "zero_odom", "beep_ms", "beep_pwm"}
DRIVE_DEADLINE_KEY = "drive_deadline_monotonic_ns"
CONTROL_KEYS = MOTION_KEYS | {"stop", DRIVE_DEADLINE_KEY}
CTRL_RE = re.compile(r"^\s*([A-Za-z0-9_]+)\s+0x[0-9a-fA-F]+\s+\(([^)]+)\)\s*:\s*(.*)$")


def daemon_request(command: str, socket_path: Path = DEFAULT_SOCKET) -> str:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(0.15)
        client.connect(str(socket_path))
        client.sendall((command.strip() + "\n").encode("ascii"))
        return client.recv(4096).decode("utf-8", "replace").strip()


def env_values(path: Path) -> dict[str, str]:
    values = {}
    if not path.exists():
        return values
    for line in path.read_text(encoding="utf-8").splitlines():
        text = line.strip()
        if text and not text.startswith("#") and "=" in text:
            key, value = text.split("=", 1)
            values[key.strip()] = value.strip()
    return values


def camera_device(env_path: Path = DEFAULT_CAMERA_ENV) -> str:
    return env_values(env_path).get("CAMERA_DEVICE", "/dev/video0")


def camera_control_values(env_path: Path = DEFAULT_CAMERA_ENV) -> dict[str, int]:
    controls = {}
    for item in env_values(env_path).get("CAMERA_CONTROLS", "").split(","):
        if "=" not in item:
            continue
        key, value = item.split("=", 1)
        try:
            controls[key.strip()] = int(value)
        except ValueError:
            pass
    return controls


def write_camera_control_values(values: dict[str, int], env_path: Path = DEFAULT_CAMERA_ENV) -> None:
    line = "CAMERA_CONTROLS=" + ",".join(f"{key}={values[key]}" for key in sorted(values))
    lines = env_path.read_text(encoding="utf-8").splitlines() if env_path.exists() else []
    for index, old in enumerate(lines):
        if old.strip().startswith("CAMERA_CONTROLS="):
            lines[index] = line
            break
    else:
        lines.append(line)
    env_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def camera_controls(env_path: Path = DEFAULT_CAMERA_ENV) -> list[dict[str, Any]]:
    device = camera_device(env_path)
    result = subprocess.run(
        ["v4l2-ctl", "-d", device, "--list-ctrls"],
        check=True,
        capture_output=True,
        text=True,
    )
    saved = camera_control_values(env_path)
    controls = []
    for line in result.stdout.splitlines():
        match = CTRL_RE.match(line)
        if not match:
            continue
        name, kind, rest = match.groups()
        attrs: dict[str, Any] = {"name": name, "type": kind, "inactive": int("inactive" in rest)}
        for key, value in re.findall(r"([a-z_]+)=(-?\d+)", rest):
            attrs[key] = int(value)
        if "value" in attrs:
            attrs["saved"] = saved.get(name)
            controls.append(attrs)
    return controls


def save_camera_controls(payload: Any, env_path: Path = DEFAULT_CAMERA_ENV) -> dict[str, Any]:
    if not isinstance(payload, dict):
        raise ValueError("camera_save_must_be_object")
    specs = {item["name"]: item for item in camera_controls(env_path)}
    saved = camera_control_values(env_path)
    device = camera_device(env_path)
    values: dict[str, int] = {}
    for key, value in payload.items():
        if not re.match(r"^[A-Za-z0-9_]+$", key) or key not in specs:
            raise ValueError(f"camera_unknown={key}")
        spec = specs[key]
        number = int(float(value))
        if ("min" in spec and number < spec["min"]) or ("max" in spec and number > spec["max"]):
            raise ValueError(f"camera_range={key}")
        values[key] = number
    if values:
        controls = ",".join(f"{key}={value}" for key, value in values.items())
        subprocess.run(["v4l2-ctl", "-d", device, "--set-ctrl", controls], check=True)
        saved.update(values)
        write_camera_control_values(saved, env_path)
    return {"changed": len(payload), "camera_controls": camera_controls(env_path)}


def commands_from_json(payload: dict[str, Any]) -> list[str]:
    if payload == {}:
        return ["state"]
    allowed = CONTROL_KEYS
    unknown = sorted(set(payload) - allowed)
    if unknown:
        raise ValueError("unsupported command")
    if payload.get("stop"):
        return ["stop"]
    suffix = ""
    if DRIVE_DEADLINE_KEY in payload:
        deadline = payload[DRIVE_DEADLINE_KEY]
        if type(deadline) is not int or not 0 <= deadline < (1 << 63):
            raise ValueError("invalid drive deadline")
        if "steering" not in payload or not {"target_encoder_rate", "motor_pwm"}.intersection(payload) or "beep_ms" in payload:
            raise ValueError("drive deadline requires a paired command")
        suffix = f" {deadline}"
    if "beep_ms" in payload:
        pwm = max(1, min(255, int(float(payload.get("beep_pwm", 1)))))
        return [f"beep {int(float(payload['beep_ms']))} {pwm}"]
    if "target_encoder_rate" in payload and "motor_pwm" in payload:
        raise ValueError("target_encoder_rate_conflicts_with_motor_pwm")
    commands = ["zero_odom"] if payload.get("zero_odom") else []
    steering = f"{float(payload['steering']):.6g}" if "steering" in payload else None
    if "target_encoder_rate" in payload:
        value = f"{float(payload['target_encoder_rate']):.6g}"
        commands.append(f"target_encoder_rate {value}" if steering is None else f"drive {steering} rate {value}{suffix}")
    elif "motor_pwm" in payload:
        value = max(-255, min(255, int(float(payload["motor_pwm"]))))
        commands.append(f"motor_pwm {value}" if steering is None else f"drive {steering} pwm {value}{suffix}")
    elif steering is not None:
        commands.append(f"steering {steering}")
    if not commands:
        raise ValueError("unsupported command")
    return commands


def reply_json(line: str) -> str:
    if line.startswith("ok"):
        state: dict[str, Any] = {"status": "ok"}
        for part in line.split()[1:]:
            if "=" not in part:
                continue
            key, value = part.split("=", 1)
            try:
                state[key] = float(value) if "." in value else int(value)
            except ValueError:
                state[key] = value
        return json.dumps(state, separators=(",", ":"))
    return json.dumps({"status": "error", "error": line}, separators=(",", ":"))


def control_reply(owner: bool, locked: bool, **extra: Any) -> str:
    data = {"status": "ok", "control_owner": int(owner), "control_locked": int(locked)}
    data.update(extra)
    return json.dumps(data, separators=(",", ":"))


def parse_ini_entries(path: Path) -> list[dict[str, Any]]:
    entries: list[dict[str, Any]] = []
    section = ""
    for line in path.read_text(encoding="utf-8").splitlines():
        text = line.strip()
        if not text or text.startswith(("#", ";")):
            continue
        if text.startswith("[") and text.endswith("]"):
            section = text[1:-1].strip()
            continue
        if "=" not in text or not section:
            continue
        key, value = (part.strip() for part in text.split("=", 1))
        spec = CONFIG_WRITES.get((section, key))
        entries.append({
            "section": section,
            "key": key,
            "value": value,
            "writable": 1 if spec else 0,
            "apply": spec["apply"] if spec else "readonly",
            "type": spec["type"] if spec else "text",
        })
    return entries


def validate_config_value(section: str, key: str, value: Any) -> str:
    spec = CONFIG_WRITES.get((section, key))
    if not spec:
        raise ValueError(f"config_readonly={section}.{key}")
    if spec["type"] == "bool":
        text = str(value).strip().lower()
        if text in ("1", "true", "yes", "on"):
            return "true"
        if text in ("0", "false", "no", "off"):
            return "false"
        raise ValueError(f"config_invalid={section}.{key}")
    try:
        if (section, key) == STEERING_CENTER:
            if isinstance(value, bool) or not float(value).is_integer():
                raise ValueError("center must be a whole number")
            value = int(float(value))
        parsed = int(value) if spec["type"] in ("int", "sign") else float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"config_invalid={section}.{key}") from exc
    if spec["type"] == "sign":
        if parsed not in (-1, 1):
            raise ValueError(f"config_range={section}.{key}")
        return str(parsed)
    if parsed < spec["min"] or parsed > spec["max"]:
        raise ValueError(f"config_range={section}.{key}")
    if spec["type"] == "int":
        return str(parsed)
    return f"{parsed:.6g}"


def normalize_config_updates(payload: Any) -> list[tuple[str, str, str]]:
    if not isinstance(payload, list):
        raise ValueError("config_updates_must_be_list")
    updates: list[tuple[str, str, str]] = []
    for item in payload:
        if not isinstance(item, dict):
            raise ValueError("config_update_must_be_object")
        section = str(item.get("section", "")).strip()
        key = str(item.get("key", "")).strip()
        value = validate_config_value(section, key, item.get("value"))
        updates.append((section, key, value))
    if not updates:
        raise ValueError("config_updates_empty")
    return updates


def replace_config(path: Path, contents: bytes) -> None:
    path = path.resolve()
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(contents)
            stream.flush()
            temporary.chmod(path.stat().st_mode & 0o777)
            os.fsync(stream.fileno())
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def save_config_updates(path: Path, payload: Any) -> dict[str, Any]:
    updates = normalize_config_updates(payload)
    pending = {(section, key): value for section, key, value in updates}
    found: set[tuple[str, str]] = set()
    section = ""
    current = path.read_text(encoding="utf-8")
    if STEERING_CENTER in pending:
        ini = configparser.ConfigParser()
        ini.read_string(current)
        limits = ini[STEERING_CENTER[0]]
        if not (int(limits.getfloat("min_us")) < int(pending[STEERING_CENTER]) < int(limits.getfloat("max_us"))):
            raise ValueError("steering_center_outside_pulse_range")
    lines = current.splitlines()
    out: list[str] = []
    for line in lines:
        text = line.strip()
        if text.startswith("[") and text.endswith("]"):
            section = text[1:-1].strip()
            out.append(line)
            continue
        if "=" in text and section:
            key = text.split("=", 1)[0].strip()
            pair = (section, key)
            if pair in pending:
                out.append(f"{key} = {pending[pair]}")
                found.add(pair)
                continue
        out.append(line)
    missing = sorted(f"{section}.{key}" for section, key in pending if (section, key) not in found)
    if missing:
        raise ValueError("config_missing=" + ",".join(missing))
    replace_config(path, ("\n".join(out) + "\n").encode())
    apply = sorted({CONFIG_WRITES[(section, key)]["apply"] for section, key, _ in updates})
    return {"changed": len(updates), "apply": apply}


def lidar_crc8(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 0xFF
    return crc


class LidarScanDecoder:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.points: list[tuple[int, int]] | None = None
        self.last_angle: int | None = None
        self.last_wrap_ms: int | None = None
        self.crc_errors = 0
        self.dropped_sweeps = 0

    def _discard_sweep(self) -> None:
        if self.points is not None:
            self.dropped_sweeps += 1
            self.points = None

    def feed(self, chunk: bytes) -> Iterator[tuple[float, int, list[tuple[int, int]]]]:
        self.buffer.extend(chunk)
        while True:
            offset = self.buffer.find(LIDAR_HEADER)
            if offset < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer.endswith(LIDAR_HEADER[:1]) else b""
                return
            del self.buffer[:offset]
            if len(self.buffer) < 47:
                return
            frame = bytes(self.buffer[:47])
            if lidar_crc8(frame[:-1]) != frame[-1]:
                del self.buffer[0]
                self.crc_errors += 1
                self._discard_sweep()
                continue
            del self.buffer[:47]
            speed, start = struct.unpack_from("<HH", frame, 2)
            end, timestamp = struct.unpack_from("<HH", frame, 42)
            span = (end - start) % 36000
            if start >= 36000 or end >= 36000 or not 1800 <= speed <= 4500 or not 100 <= span <= 2000:
                self._discard_sweep()
                self.last_angle = self.last_wrap_ms = None
                continue
            for index in range(12):
                angle = (start + (span * index + 5) // 11) % 36000
                if self.last_angle is not None:
                    step = (angle - self.last_angle + 18000) % 36000 - 18000
                    if step <= 0:
                        if step < -200:
                            self._discard_sweep()
                        continue
                    if angle < self.last_angle:
                        if self.points is not None:
                            closes_circle = (self.points[0][0] - self.last_angle) % 36000 <= 200 if self.points else False
                            if len(self.points) >= 250 and step <= 200 and closes_circle:
                                elapsed = (timestamp - self.last_wrap_ms) % 65536 if self.last_wrap_ms is not None else 0
                                hz = 1000 / elapsed if 80 <= elapsed <= 225 else speed / 360
                                yield round(hz, 2), speed, self.points
                            else:
                                self._discard_sweep()
                        self.points = []
                        self.last_wrap_ms = timestamp
                    elif step > 200:
                        self._discard_sweep()
                self.last_angle = angle
                if self.points is not None:
                    distance, = struct.unpack_from("<H", frame, 6 + index * 3)
                    self.points.append((angle, distance))


def lidar_forward_angle(config_path: Path) -> float | None:
    config = configparser.ConfigParser(interpolation=None)
    try:
        config.read(config_path, encoding="utf-8")
        angle = config.getfloat("lidar", "forward_deg", fallback=None)
    except (ValueError, configparser.Error):
        return None
    return angle if angle is not None and 0 <= angle < 360 else None


def lidar_front_sweep(points: list[tuple[int, int]], forward_deg: float) -> list[tuple[int, int]]:
    forward_cd = forward_deg * 100
    return [(angle, distance) for angle, distance in points
            if abs((angle - forward_cd + 18000) % 36000 - 18000) <= 9000]


def fit_wall_segments(points: list[tuple[float, float]]) -> Iterator[list[int]]:
    if len(points) < 9:
        return
    count = len(points)
    cx = sum(x for x, _ in points) / count
    cy = sum(y for _, y in points) / count
    xx = sum((x - cx) ** 2 for x, _ in points)
    yy = sum((y - cy) ** 2 for _, y in points)
    xy = sum((x - cx) * (y - cy) for x, y in points)
    a = 0.5 * math.atan2(2 * xy, xx - yy)
    dx, dy = math.cos(a), math.sin(a)
    residuals = [abs((x - cx) * dy - (y - cy) * dx) for x, y in points]
    if max(residuals) > 29:
        if count >= 18:
            split = max(range(8, count - 8), key=residuals.__getitem__)
            yield from fit_wall_segments(points[:split + 1])
            yield from fit_wall_segments(points[split:])
        return
    projections = [(x - cx) * dx + (y - cy) * dy for x, y in points]
    start, end = min(projections), max(projections)
    if end - start >= 200:
        yield [round(cx + start * dx), round(cy + start * dy),
               round(cx + end * dx), round(cy + end * dy)]


def lidar_course(points: list[tuple[int, int]], forward_deg: float) -> dict[str, Any]:
    """Forward +x and left +y in millimetres, with the LiDAR as the origin."""
    walls, group, front = [], [], []
    observed = 0
    prior_angle = None
    for angle, distance in points:
        theta = math.radians(angle / 100 - forward_deg)
        x, y = distance * math.cos(theta), -distance * math.sin(theta)
        if x > 0:
            if abs(y) <= 170:
                front.append(x)
            if abs(y) < x * 0.24:
                observed += 1
        valid = 100 <= distance <= 4000
        if group and (not valid or abs(theta - prior_angle) > 0.09
                      or math.dist(group[-1], (x, y)) > 65 + distance * 0.065):
            walls.extend(fit_wall_segments(group))
            group.clear()
        if valid:
            group.append((x, y))
            prior_angle = theta
    walls.extend(fit_wall_segments(group))

    left, right = None, None
    for x0, y0, x1, y1 in walls:
        if (x1 - x0 < 200 or abs(y1 - y0) > 0.49 * (x1 - x0)
                or not x0 - 150 <= 0 <= x1 + 150):
            continue
        heading = math.degrees(math.atan2(y1 - y0, x1 - x0))
        intercept = y0 - x0 * (y1 - y0) / (x1 - x0)
        wall = {"mm": round(abs(intercept)), "heading_deg": round(heading, 1),
                "segment": [x0, y0, x1, y1]}
        if intercept > 0 and (left is None or wall["mm"] < left["mm"]):
            left = wall
        if intercept < 0 and (right is None or wall["mm"] < right["mm"]):
            right = wall
    return {"forward_deg": forward_deg,
            "front_mm": round(min(front)) if front and observed >= 16 else None,
            "left": left, "right": right, "segments": walls}


class LidarPreview:
    def __init__(self, device: Path | None, forward_deg: float | None = None) -> None:
        self.device = device if os.name == "posix" else None
        self.forward_deg = forward_deg
        self.changed = threading.Condition()
        self.stop = threading.Event()
        self.thread: threading.Thread | None = None
        self.last_requested = self.started_at = self.retry_at = 0.0
        self.status = "unconfigured" if self.device is None else "waiting"
        self.latest: tuple[float, dict[str, Any], bytes] | None = None
        self.sequence = 0
        self.revision = 0
        self.subscribers = 0

    def _start_worker(self, now: float) -> None:
        if self.device is None or self.thread is not None or now < self.retry_at or self.stop.is_set():
            return
        self.status = "waiting"
        self.started_at = now
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        self.revision += 1
        self.changed.notify_all()

    def _snapshot(self, now: float) -> tuple[dict[str, Any], bytes]:
        if self.latest is not None:
            updated, scan, encoded = self.latest
            age = now - updated
            if age <= 0.55:
                if scan["course"] is None:
                    return {"status": "uncalibrated"}, b""
                return {"status": "live", "age_ms": round(age * 1000),
                        "scan_monotonic_ns": round(updated * 1_000_000_000), **scan}, encoded
            return {"status": "no_scan"}, b""
        if self.thread is not None and now - self.started_at > 2:
            return {"status": "no_scan"}, b""
        return {"status": self.status}, b""

    def snapshot(self, *, request_scan: bool, after: int | None = None) -> dict[str, Any]:
        with self.changed:
            now = time.monotonic()
            if request_scan and self.device is not None:
                self.last_requested = now
                self._start_worker(now)
                if after == self.sequence and self.thread is not None:
                    if not self.changed.wait_for(
                        lambda: self.sequence != after or self.thread is None or self.stop.is_set(),
                        timeout=0.11,
                    ):
                        return {"status": "waiting"}
                    now = time.monotonic()
            return self._snapshot(now)[0]

    def subscribe(self) -> None:
        with self.changed:
            self.subscribers += 1
            self._start_worker(time.monotonic())

    def unsubscribe(self) -> None:
        with self.changed:
            self.subscribers -= 1

    def wait_for_update(self, seen: int) -> tuple[int, dict[str, Any], bytes]:
        with self.changed:
            self._start_worker(time.monotonic())
            if seen == self.revision and not self.stop.is_set():
                self.changed.wait(timeout=0.15)
            status, encoded = self._snapshot(time.monotonic())
            return self.revision, status, encoded

    def close(self) -> None:
        self.stop.set()
        with self.changed:
            thread = self.thread
            self.changed.notify_all()
        if thread is not None:
            thread.join(timeout=1)

    def _read(self) -> None:
        import fcntl
        import termios

        status = "waiting"
        fd = previous = None
        started = False

        def uart_errors(port: int) -> int | None:
            try:
                counters = fcntl.ioctl(port, 0x545D, bytes(80))  # TIOCGICOUNT
                return sum(struct.unpack("20i", counters)[6:11])
            except OSError:
                return None

        def send(port: int, command: bytes) -> None:
            if os.write(port, command) != len(command):
                raise OSError("partial LiDAR command")

        try:
            fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            previous = termios.tcgetattr(fd)
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CREAD | termios.CLOCAL | termios.CS8
            attrs[4] = attrs[5] = termios.B230400
            attrs[6][termios.VMIN] = 1
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)
            initial_uart_errors = uart_errors(fd)
            send(fd, LIDAR_START)
            started = True
            if self.stop.wait(0.1):
                return
            send(fd, LIDAR_SPEED_3600)
            last_scan = time.monotonic()
            next_speed_command = last_scan + 1.0
            parser = LidarScanDecoder()
            while not self.stop.is_set():
                with self.changed:
                    if not self.subscribers and time.monotonic() - self.last_requested > 3:
                        break
                if time.monotonic() - last_scan > 4:
                    status = "no_scan"
                    break
                if not select.select([fd], [], [], 0.15)[0]:
                    continue
                try:
                    data = os.read(fd, 65536)
                except BlockingIOError:
                    continue
                if not data:
                    raise OSError("LiDAR port closed")
                for hz, speed, points in parser.feed(data):
                    last_scan = time.monotonic()
                    if speed < 3300 and last_scan >= next_speed_command:
                        send(fd, LIDAR_SPEED_3600)
                        next_speed_command = last_scan + 1.0
                    # Match the reference's upside-down mount while preserving acquisition order.
                    if LIDAR_MOUNT_INVERTED:
                        points = [((-angle) % 36000, distance) for angle, distance in points]
                    sweep_end_cd = points[-1][0]
                    course = None
                    if self.forward_deg is not None:
                        points = lidar_front_sweep(points, self.forward_deg)
                        course = {**lidar_course(points, self.forward_deg), "fov_deg": 180}
                    else:
                        points = []
                    encoded = b"".join(LIDAR_PREVIEW_POINT.pack(*point) for point in points)
                    current_uart_errors = uart_errors(fd)
                    uart_error_count = None
                    if initial_uart_errors is not None and current_uart_errors is not None:
                        uart_error_count = max(0, current_uart_errors - initial_uart_errors)
                    with self.changed:
                        self.sequence += 1
                        scan = {"sequence": self.sequence, "hz": hz, "points": points, "course": course,
                                "sweep_end_cd": sweep_end_cd, "sweep_direction": -1 if LIDAR_MOUNT_INVERTED else 1,
                                "crc_errors": parser.crc_errors, "dropped_sweeps": parser.dropped_sweeps,
                                "uart_errors": uart_error_count}
                        self.latest = last_scan, scan, encoded
                        self.revision += 1
                        self.changed.notify_all()
        except (OSError, termios.error):
            status = "serial_error"
        finally:
            if fd is not None:
                try:
                    if started:
                        os.write(fd, LIDAR_STOP)
                        termios.tcdrain(fd)
                    if previous is not None:
                        termios.tcsetattr(fd, termios.TCSANOW, previous)
                except (OSError, termios.error):
                    status = "serial_error"
                finally:
                    os.close(fd)
            with self.changed:
                self.latest = None
                self.status = status
                self.retry_at = time.monotonic() + (1 if status != "waiting" else 0)
                self.thread = None
                self.revision += 1
                self.changed.notify_all()


class LidarLapRun:
    def __init__(self, program: Path) -> None:
        self.program = program.resolve()
        self.open_line = LIDAR_MAP_FILES[-1].with_name("open-line.npz")
        self.lock = threading.Lock()
        self.process: subprocess.Popen[str] | None = None
        self.info: dict[str, Any] = {"status": "idle"}
        self.saved_preview = None

    def _view(self) -> dict[str, Any]:
        return {**self.info, "available": self.program.is_file()}

    def course_preview(self):
        source = self.open_line.with_name("map.npz")
        try:
            stamps = source.stat().st_mtime_ns, self.open_line.stat().st_mtime_ns
            if self.saved_preview is not None and self.saved_preview[0] == stamps:
                return self.saved_preview[1]
            import numpy as np
            from cvpilot.course_map import CELL_MM, LapLine, map_grid_payload

            with np.load(source, allow_pickle=False) as data:
                if int(data["resolution_mm"]) != CELL_MM:
                    return None
                grid = map_grid_payload(data["evidence"], data["origin"].tolist())
                pose = data["pose"].tolist()
            line = LapLine(self.open_line)
        except (OSError, ValueError, KeyError, ImportError):
            return None
        payload = {"status": "parked", "updated_ms": max(stamps) // 1000000, "grid": grid,
                   "line": np.vstack((line.xy, line.xy[:1])).tolist(),
                   "gate": [line.start.x, line.start.y, line.start.yaw],
                   "start": [line.parking.x, line.parking.y], "pose": pose,
                   "planned": [], "trace": [], "laps": 0}
        self.saved_preview = stamps, payload
        return payload

    def status(self) -> dict[str, Any]:
        with self.lock:
            return self._view()

    def start(self, mode: str) -> dict[str, Any]:
        with self.lock:
            if self.process is not None:
                return self._view()
            if not self.program.is_file():
                return {"status": "unavailable", "available": False}
            app = self.program.parent.parent
            arguments = ("--benchmark", "rolling", "--line", str(self.open_line), *LIDAR_LAP_ARGUMENTS[mode])
            try:
                process = subprocess.Popen(
                    [sys.executable, "-u", str(self.program), "--execute", *arguments],
                    cwd=app, env={**os.environ, "PYTHONPATH": str(app)},
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf-8", errors="replace",
                )
            except OSError:
                self.info = {"status": "blocked", "reason": "Could not launch LiDAR navigation"}
                return self._view()
            self.process = process
            self.info = {"status": "active", "mode": mode}
            threading.Thread(target=self._collect, args=(process,), daemon=True).start()
            return self._view()

    def stop(self) -> dict[str, Any]:
        with self.lock:
            if self.process is not None and self.info["status"] == "active" and self.process.poll() is None:
                self.info["status"] = "stopping"
                try:
                    self.process.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
            return self._view()

    def _collect(self, process: subprocess.Popen[str]) -> None:
        result = {}
        assert process.stdout is not None
        with process.stdout as output:
            for line in output:
                print(line, end="", flush=True)
                try:
                    row = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if not isinstance(row, dict):
                    continue
                if row.get("event") == "benchmark" and isinstance(row.get("directory"), str):
                    with self.lock:
                        self.info["run_id"] = Path(row["directory"]).name
                elif row.get("event") in ("result", "blocked"):
                    result = {key: row[key] for key in ("status", "parked", "laps", "reason", "recording_complete")
                              if key in row}
        returncode = process.wait()
        with self.lock:
            status = "interrupted" if self.info["status"] == "stopping" else "blocked"
            if status == "blocked" and not result:
                result["reason"] = "LiDAR navigation exited before reporting a result"
            self.info.update({"status": status, **result, "returncode": returncode})
            self.process = None


class WebSocketServer:
    def __init__(
        self,
        host: str,
        port: int,
        socket_path: Path,
        static_dir: Path,
        config_path: Path,
        lidar_device: Path | None = None,
    ) -> None:
        self.host = host
        self.port = port
        self.socket_path = socket_path
        self.static_dir = static_dir
        self.config_path = config_path
        self.lidar = LidarPreview(lidar_device, lidar_forward_angle(config_path))
        self.lidar_lap = LidarLapRun(static_dir.resolve().parent / "cvpilot/lidar_nav.py")
        self.config_lock = threading.Lock()
        self.control_lock = threading.RLock()
        self.control_stacks: dict[int, list[str]] = {}
        self.control_owner: str | None = None

    def serve_forever(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self.host, self.port))
            server.listen(8)
            while True:
                conn, _ = server.accept()
                threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        with conn:
            request = conn.recv(4096).decode("utf-8", "replace")
            method, target = request_target(request)
            headers = {}
            for line in request.splitlines()[1:]:
                if not line:
                    break
                name, _, value = line.partition(":")
                headers.setdefault(name.lower(), value.strip())
            key = headers.get("sec-websocket-key")
            if not key:
                self._serve_http(conn, method, target, headers)
                return
            if target not in ("/ws", "/lidar/ws"):
                conn.sendall(http_response(404, b"not found\n"))
                return
            if target == "/lidar/ws":
                if method != "GET":
                    conn.sendall(http_response(405, b"method not allowed\n", method=method))
                    return
                origin, host = headers.get("origin"), headers.get("host")
                if origin is not None and (host is None or origin not in (f"http://{host}", f"https://{host}")):
                    conn.sendall(http_response(403, b"origin not allowed\n"))
                    return
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
            course = target == "/lidar/ws" and LIDAR_COURSE_PROTOCOL in {
                protocol.strip() for protocol in headers.get("sec-websocket-protocol", "").split(",")
            }
            protocol_header = f"Sec-WebSocket-Protocol: {LIDAR_COURSE_PROTOCOL}\r\n" if course else ""
            conn.sendall(
                (
                    "HTTP/1.1 101 Switching Protocols\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {accept}\r\n{protocol_header}\r\n"
                ).encode("ascii")
            )
            if target == "/lidar/ws":
                self._stream_lidar(conn, course=course)
                return
            client_id = uuid.uuid4().hex
            try:
                while True:
                    payload = self._recv(conn)
                    if payload is None:
                        return
                    reply = self._dispatch(payload, client_id)
                    self._send(conn, reply)
            finally:
                self._release_control(client_id)

    def _stream_lidar(self, conn: socket.socket, *, course: bool = False) -> None:
        conn.settimeout(0.65)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        revision = -1
        last_sent = None
        next_ping = time.monotonic() + 5
        waiting_for_pong = False
        self.lidar.subscribe()
        try:
            while not self.lidar.stop.is_set():
                if select.select([conn], [], [], 0)[0]:
                    frame = self._recv_lidar_control(conn)
                    if frame is None:
                        return
                    opcode, payload = frame
                    if opcode == 8:
                        self._send_frame(conn, 8, payload)
                        return
                    if opcode == 9:
                        self._send_frame(conn, 10, payload)
                    if opcode == 10 and not payload:
                        waiting_for_pong = False
                now = time.monotonic()
                if now >= next_ping:
                    if waiting_for_pong:
                        return
                    self._send_frame(conn, 9, b"")
                    waiting_for_pong = True
                    next_ping = now + 5
                revision, scan, points = self.lidar.wait_for_update(revision)
                marker = (scan["status"], scan.get("sequence"))
                if marker == last_sent:
                    continue
                if scan["status"] == "live":
                    if course:
                        self._send(conn, json.dumps({"type": "course", "sequence": scan["sequence"],
                                                     "course": scan["course"]}, separators=(",", ":")))
                    header = LIDAR_PREVIEW_HEADER.pack(
                        b"PTL1", scan["sequence"], round(scan["hz"] * 100), len(scan["points"]), scan["age_ms"],
                    )
                    self._send_frame(conn, 2, header + points)
                else:
                    self._send(conn, json.dumps(scan, separators=(",", ":")))
                last_sent = marker
        except OSError:
            pass
        finally:
            self.lidar.unsubscribe()

    @staticmethod
    def _recv_lidar_control(conn: socket.socket) -> tuple[int, bytes] | None:
        def read_exact(count: int) -> bytes:
            result = bytearray()
            while len(result) < count:
                chunk = conn.recv(count - len(result))
                if not chunk:
                    break
                result.extend(chunk)
            return bytes(result)

        header = read_exact(2)
        if len(header) != 2:
            return None
        opcode = header[0] & 0x0F
        length = header[1] & 0x7F
        if header[0] not in (0x88, 0x89, 0x8A) or not header[1] & 0x80 or length > 125 or (opcode == 8 and length == 1):
            WebSocketServer._send_frame(conn, 8, struct.pack("!H", 1002))
            return None
        mask_and_data = read_exact(4 + length)
        if len(mask_and_data) != 4 + length:
            return None
        return opcode, bytes(value ^ mask_and_data[index % 4] for index, value in enumerate(mask_and_data[4:]))

    def _serve_http(self, conn: socket.socket, method: str, target: str, headers: dict[str, str]) -> None:
        if target == "/lidar/run":
            if method in ("POST", "DELETE"):
                host = headers.get("host")
                if not host or headers.get("origin") not in (f"http://{host}", f"https://{host}"):
                    conn.sendall(http_response(403, b"origin not allowed\n", method=method))
                    return
            if method == "POST":
                mode = headers.get("x-pi-tractor-lidar-mode", "obstacle")
                if mode not in LIDAR_LAP_ARGUMENTS:
                    conn.sendall(http_response(400, b"unknown LiDAR lap mode\n", method=method))
                    return
                run = self.lidar_lap.start(mode)
            elif method == "DELETE":
                run = self.lidar_lap.stop()
            elif method in ("GET", "HEAD"):
                run = self.lidar_lap.status()
            else:
                conn.sendall(http_response(405, b"method not allowed\n", method=method))
                return
            data = json.dumps(run, separators=(",", ":")).encode()
            conn.sendall(http_response(200, data, "application/json; charset=utf-8", method=method))
            return
        if target == "/discover":
            cors = (f"Access-Control-Allow-Origin: {DISCOVERY_ORIGIN}\r\n"
                    "Vary: Origin\r\n") if headers.get("origin") == DISCOVERY_ORIGIN else ""
            if method == "OPTIONS" and cors and headers.get("access-control-request-method") == "GET":
                conn.sendall(http_response(204, b"", extra_headers=(
                    cors + "Access-Control-Allow-Methods: GET\r\n"
                    "Access-Control-Allow-Private-Network: true\r\n"
                )))
                return
            if method in ("GET", "HEAD"):
                body = json.dumps({"project": "pi-tractor", "hostname": socket.gethostname()}).encode()
                conn.sendall(http_response(200, body, "application/json; charset=utf-8", method=method, extra_headers=cors))
                return
        if method not in ("GET", "HEAD"):
            conn.sendall(http_response(405, b"method not allowed\n", method=method))
            return
        if target == "/favicon.ico":
            conn.sendall(http_response(204, b"", method=method))
            return
        if target == "/lidar/scan":
            last = headers.get("x-pi-tractor-lidar-after", "")
            after = int(last) if len(last) <= 20 and last.isascii() and last.isdecimal() else None
            scan = self.lidar.snapshot(request_scan=method == "GET", after=after)
            data = json.dumps(scan, separators=(",", ":")).encode()
            conn.sendall(http_response(200, data, "application/json; charset=utf-8", method=method))
            return
        if target == "/lidar/map":
            for path in LIDAR_MAP_FILES:
                try:
                    body = path.read_bytes()
                except OSError:
                    continue
                break
            else:
                preview = self.lidar_lap.course_preview() or {"status": "waiting"}
                body = json.dumps(preview, separators=(",", ":")).encode()
            if b'"grid":' in body and b'"line":' not in body:
                preview = self.lidar_lap.course_preview()
                if preview is not None:
                    data = json.loads(body)
                    if data.get("grid", {}).get("origin") == preview["grid"]["origin"]:
                        body = json.dumps({**data, "line": preview["line"], "gate": preview["gate"]},
                                          separators=(",", ":")).encode()
            conn.sendall(http_response(200, body, "application/json; charset=utf-8", method=method))
            return
        if target not in ("/", "/index.html"):
            conn.sendall(http_response(404, b"not found\n", method=method))
            return
        try:
            body = (self.static_dir / "index.html").read_bytes()
        except OSError:
            conn.sendall(http_response(404, b"index.html missing\n", method=method))
            return
        conn.sendall(http_response(200, body, "text/html; charset=utf-8", method=method))

    def _dispatch(self, payload: str, client_id: str) -> str:
        try:
            data = json.loads(payload)
            if data == {}:
                return self._state_reply(client_id)
            if data.get("control_state"):
                return control_reply(*self._control_state(client_id))
            if data == {"stop": True}:
                with self.control_lock:
                    if self.control_owner in self.control_stacks.get(FIELD_CONTROL_PRIORITY, ()):
                        self.control_stacks.pop(FIELD_CONTROL_PRIORITY)
                        self._refresh_control_owner_locked()
                        return self._state_reply(client_id)
            if "steering_calibration_claim" in data:
                if data["steering_calibration_claim"] is not True or len(data) != 1:
                    raise ValueError("invalid_steering_calibration_claim")
                with self.control_lock:
                    self._require_stationary_chassis()
                    self._claim_control(client_id, STEERING_TEST_PRIORITY)
                    return self._state_reply(client_id)
            if "control_claim" in data:
                if set(data) != {"control_claim"} or isinstance(data["control_claim"], bool):
                    raise ValueError("control_claim_must_be_separate")
                self._claim_control(client_id, int(data["control_claim"]))
                return self._state_reply(client_id, reveal_control=True)
            if data.get("config_get"):
                return self._config_reply()
            if "config_save" in data:
                updates = normalize_config_updates(data["config_save"])
                if any((section, key) == STEERING_CENTER for section, key, _ in updates):
                    with self.control_lock:
                        if self.control_owner != client_id or client_id not in self.control_stacks.get(STEERING_TEST_PRIORITY, ()):
                            raise ValueError("steering_calibration_requires_test_control")
                        self._require_stationary_chassis()
                        return self._save_config(data["config_save"], rollback=True)
                return self._save_config(data["config_save"])
            if data.get("camera_get"):
                return json.dumps({"status": "ok", "camera_controls": camera_controls()}, separators=(",", ":"))
            if "camera_save" in data:
                return json.dumps({"status": "ok", **save_camera_controls(data["camera_save"])}, separators=(",", ":"))
            with self.control_lock:
                if not CONTROL_KEYS.intersection(data) or self.control_owner == client_id:
                    line = ""
                    for command in commands_from_json(data):
                        line = daemon_request(command, self.socket_path)
                        if line.startswith("err"):
                            break
                    return self._reply_with_control(line, client_id)
            return self._state_reply(client_id)
        except Exception as exc:
            return json.dumps({"status": "error", "error": str(exc)}, separators=(",", ":"))

    def _control_state(self, client_id: str) -> tuple[bool, bool]:
        with self.control_lock:
            return self.control_owner == client_id, self.control_owner is not None

    def _claim_control(self, client_id: str, priority: int) -> None:
        with self.control_lock:
            self._release_control_locked(client_id)
            self.control_stacks.setdefault(priority, []).append(client_id)
            self._refresh_control_owner_locked()

    def _release_control(self, client_id: str) -> bool:
        with self.control_lock:
            was_owner = self.control_owner == client_id
            self._release_control_locked(client_id)
            self._refresh_control_owner_locked()
            return was_owner

    def _refresh_control_owner_locked(self) -> None:
        previous_owner = self.control_owner
        priority = max(self.control_stacks, default=None)
        self.control_owner = self.control_stacks[priority][-1] if priority is not None else None
        if previous_owner is not None and previous_owner != self.control_owner:
            if previous_owner in self.control_stacks.get(FIELD_CONTROL_PRIORITY, ()):
                self._release_control_locked(previous_owner)
            try:
                daemon_request("stop", self.socket_path)
            except OSError:
                # chassisd also expires the old target if its socket is unavailable here.
                pass

    def _release_control_locked(self, client_id: str) -> None:
        for priority in list(self.control_stacks):
            self.control_stacks[priority] = [item for item in self.control_stacks[priority] if item != client_id]
            if not self.control_stacks[priority]:
                del self.control_stacks[priority]

    def _reply_with_control(self, line: str, client_id: str) -> str:
        data = json.loads(reply_json(line))
        owner, locked = self._control_state(client_id)
        data["control_owner"] = int(owner)
        data["control_locked"] = int(locked)
        return json.dumps(data, separators=(",", ":"))

    def _state_reply(self, client_id: str, reveal_control: bool = True) -> str:
        line = daemon_request("state", self.socket_path)
        return self._reply_with_control(line, client_id) if reveal_control else reply_json(line)

    def _require_stationary_chassis(self) -> None:
        state = json.loads(reply_json(daemon_request("state", self.socket_path)))
        if state.get("status") != "ok" or any(state.get(name) != 0 for name in (
            "motor_enable", "motor_pwm", "target_encoder_rate", "measured_encoder_rate",
        )):
            raise ValueError("steering_calibration_requires_stationary_chassis")

    def _config_reply(self) -> str:
        with self.config_lock:
            entries = parse_ini_entries(self.config_path)
        return json.dumps({"status": "ok", "config": entries}, separators=(",", ":"))

    @staticmethod
    def _reload_chassis() -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["env", "A733_WS_RESTART=0", "A733_CONFIG_ONLY=1", "/root/install_chassis_service.sh"],
            check=True,
            capture_output=True,
            text=True,
        )

    def _save_config(self, payload: Any, *, rollback: bool = False) -> str:
        with self.config_lock:
            previous = self.config_path.read_bytes() if rollback else None
            result = save_config_updates(self.config_path, payload)
            if "reload_kernel" in result["apply"]:
                try:
                    done = self._reload_chassis()
                except (OSError, subprocess.SubprocessError):
                    if previous is not None:
                        replace_config(self.config_path, previous)
                        self._reload_chassis()
                    raise
                if "needs_reboot" in done.stdout:
                    result["apply"] = ["reboot"]
                    result["message"] = done.stdout.strip().splitlines()[0]
            if "reload_chassisd" in result["apply"] and "reboot" not in result["apply"]:
                daemon_request("reload_config", self.socket_path)
            entries = parse_ini_entries(self.config_path)
        return json.dumps({"status": "ok", "config": entries, **result}, separators=(",", ":"))

    @staticmethod
    def _recv(conn: socket.socket) -> str | None:
        header = conn.recv(2)
        if len(header) < 2:
            return None
        opcode = header[0] & 0x0F
        length = header[1] & 0x7F
        if opcode == 8:
            return None
        if length == 126:
            length = int.from_bytes(conn.recv(2), "big")
        elif length == 127:
            length = int.from_bytes(conn.recv(8), "big")
        masked = bool(header[1] & 0x80)
        mask = conn.recv(4) if masked else b""
        data = bytearray()
        while len(data) < length:
            chunk = conn.recv(length - len(data))
            if not chunk:
                return None
            data.extend(chunk)
        if masked:
            for index in range(len(data)):
                data[index] ^= mask[index % 4]
        return data.decode("utf-8", "replace")

    @staticmethod
    def _send(conn: socket.socket, payload: str) -> None:
        WebSocketServer._send_frame(conn, 1, payload.encode("utf-8"))

    @staticmethod
    def _send_frame(conn: socket.socket, opcode: int, data: bytes) -> None:
        first = 0x80 | opcode
        if len(data) < 126:
            header = bytes([first, len(data)])
        elif len(data) < 65536:
            header = bytes([first, 126]) + len(data).to_bytes(2, "big")
        else:
            header = bytes([first, 127]) + len(data).to_bytes(8, "big")
        conn.sendall(header + data)


def http_response(status: int, body: bytes, content_type: str = "text/plain; charset=utf-8", *,
                  method: str = "GET", extra_headers: str = "") -> bytes:
    head = (
        f"HTTP/1.1 {status} {HTTP_REASONS.get(status, 'Status')}\r\n"
        f"Content-Type: {content_type}\r\n"
        f"Content-Length: {len(body)}\r\n"
        "Cache-Control: no-store\r\n"
        f"{extra_headers}"
        "Connection: close\r\n\r\n"
    ).encode("ascii")
    return head if method == "HEAD" else head + body


def request_target(request: str) -> tuple[str, str]:
    first = request.splitlines()[0] if request else ""
    parts = first.split()
    if len(parts) < 2:
        return "", ""
    return parts[0], parts[1].split("?", 1)[0]


def self_check() -> None:
    rays = []
    for angle in range(360):
        dx, dy = math.cos(math.radians(angle)), -math.sin(math.radians(angle))
        x_limit = (1250 if dx > 0 else -500) / dx if abs(dx) > 1e-9 else math.inf
        y_limit = (670 if dy > 0 else -300) / dy if abs(dy) > 1e-9 else math.inf
        rays.append(((angle + 91) % 360 * 100, round(min(x_limit, y_limit))))
    rays.sort(reverse=True)
    front_rays = lidar_front_sweep(rays, 91)
    assert len(front_rays) == 181 and front_rays[0][0] == 18100 and front_rays[-1][0] == 100
    assert lidar_front_sweep([(35900, 100), (8900, 200), (26900, 300), (26899, 400), (17900, 500)], 359) == [
        (35900, 100), (8900, 200), (26900, 300)]
    course = lidar_course(front_rays, 91)
    assert abs(course["front_mm"] - 1250) <= 3
    assert abs(course["left"]["mm"] - 670) <= 5
    assert abs(course["right"]["mm"] - 300) <= 5
    assert lidar_course([(angle, 0) for angle, _ in rays], 91)["front_mm"] is None
    assert all(lidar_crc8(command[:-1]) == command[-1] for command in (LIDAR_START, LIDAR_SPEED_3600, LIDAR_STOP))
    assert commands_from_json({}) == ["state"]
    assert commands_from_json({"stop": True}) == ["stop"]
    assert commands_from_json({"steering": 0}) == ["steering 0"]
    assert commands_from_json({"zero_odom": True}) == ["zero_odom"]
    assert commands_from_json({"beep_ms": 120}) == ["beep 120 1"]
    assert commands_from_json({"beep_ms": 120, "beep_pwm": 8}) == ["beep 120 8"]
    assert commands_from_json({"motor_pwm": 16}) == ["motor_pwm 16"]
    assert commands_from_json({"motor_pwm": 999}) == ["motor_pwm 255"]
    assert commands_from_json({"target_encoder_rate": 600}) == ["target_encoder_rate 600"]
    assert commands_from_json({"target_encoder_rate": -12.5}) == ["target_encoder_rate -12.5"]
    assert commands_from_json({"motor_pwm": 16, "steering": -0.25}) == ["drive -0.25 pwm 16"]
    assert commands_from_json({"target_encoder_rate": -12.5, "steering": 0}) == ["drive 0 rate -12.5"]
    assert commands_from_json({"zero_odom": True, "target_encoder_rate": 500, "steering": 0}) == ["zero_odom", "drive 0 rate 500"]
    assert commands_from_json({"target_encoder_rate": 500, "steering": 0, "drive_deadline_monotonic_ns": 123}) == [
        "drive 0 rate 500 123",
    ]
    for payload in (
        {"unknown_command": 50},
        {"target_encoder_rate": 1, "motor_pwm": 16},
        {"motor_pwm": 16, "priority": 100},
        {"steering": 0, "drive_deadline_monotonic_ns": 123},
        {"steering": 0, "motor_pwm": 16, "drive_deadline_monotonic_ns": True},
        {"steering": 0, "motor_pwm": 16, "drive_deadline_monotonic_ns": -1},
        {"steering": 0, "motor_pwm": 16, "drive_deadline_monotonic_ns": 1 << 63},
    ):
        try:
            commands_from_json(payload)
            raise AssertionError("unsupported command accepted")
        except ValueError:
            pass
    parsed = json.loads(reply_json("ok count=1 direction=-1 measured_encoder_rate=0.000"))
    assert parsed["status"] == "ok"
    assert parsed["count"] == 1
    assert parsed["direction"] == -1
    assert parsed["measured_encoder_rate"] == 0.0
    assert http_response(200, b"ok").startswith(b"HTTP/1.1 200 OK\r\n")
    assert http_response(404, b"missing", method="HEAD").endswith(b"\r\n\r\n")
    assert request_target("GET /ws HTTP/1.1\r\n\r\n") == ("GET", "/ws")
    assert request_target("GET /?x=1 HTTP/1.1\r\n\r\n") == ("GET", "/")
    import tempfile
    with tempfile.TemporaryDirectory() as temp_dir:
        config = Path(temp_dir) / "chassis.ini"
        config.write_text(
            "[service]\nhz = 50\n\n[safety]\ncommand_timeout_ms = 2000\n\n[pwm.steering]\nsteering_direction_revert = false\n"
            "min_us = 500.0\ncenter_us = 1500.0\nmax_us = 2500.0\n\n"
            "[pwm.motor]\nforward_channel = 3\nreverse_channel = 8\n\n"
            "[drive.pid]\nfeedforward_pwm = 42\nkp = 0.01\nki = 0\nkd = 0\n"
            "forward_count_sign = 1\nreverse_count_sign = -1\n"
            "forward_deadband_pwm = 43\nreverse_deadband_pwm = 41\nmax_pwm = 255\n\n"
            "[aux]\nbutton_pin = 40\nbutton_line = 39\nsensor_pin = 38\nsensor_line = 40\n"
            "button_debounce_ms = 50\nbutton_long_ms = 1000\nbutton_reset_ms = 3000\nsensor_debounce_ms = 200\n"
            "sensor_target_count = 1\nsensor_stop_delay_ms = 1000\n",
            encoding="utf-8",
        )
        entries = parse_ini_entries(config)
        assert any(item["section"] == "service" and item["key"] == "hz" and item["writable"] for item in entries)
        result = save_config_updates(config, [{"section": "service", "key": "hz", "value": 60}])
        assert result["apply"] == ["reload_chassisd"]
        assert "hz = 60" in config.read_text(encoding="utf-8")
        result = save_config_updates(config, [{"section": "safety", "key": "command_timeout_ms", "value": 1500}])
        assert result["apply"] == ["reload_kernel"]
        assert "command_timeout_ms = 1500" in config.read_text(encoding="utf-8")
        result = save_config_updates(config, [
            {"section": "service", "key": "hz", "value": 55},
            {"section": "safety", "key": "command_timeout_ms", "value": 1600},
        ])
        assert result["apply"] == ["reload_chassisd", "reload_kernel"]
        save_config_updates(config, [{"section": "drive.pid", "key": "forward_deadband_pwm", "value": 44}])
        assert "forward_deadband_pwm = 44" in config.read_text(encoding="utf-8")
        save_config_updates(config, [{"section": "pwm.steering", "key": "steering_direction_revert", "value": "yes"}])
        assert "steering_direction_revert = true" in config.read_text(encoding="utf-8")
        save_config_updates(config, [{"section": "aux", "key": "button_line", "value": 41}])
        assert "button_line = 41" in config.read_text(encoding="utf-8")
        save_config_updates(config, [{"section": "aux", "key": "button_reset_ms", "value": 3500}])
        assert "button_reset_ms = 3500" in config.read_text(encoding="utf-8")
        result = save_config_updates(config, [{"section": "aux", "key": "sensor_target_count", "value": 3}])
        assert result["apply"] == ["reload_chassisd"]
        assert "sensor_target_count = 3" in config.read_text(encoding="utf-8")
        save_config_updates(config, [{"section": "aux", "key": "sensor_stop_delay_ms", "value": 1200}])
        assert "sensor_stop_delay_ms = 1200" in config.read_text(encoding="utf-8")
        try:
            save_config_updates(config, [{"section": "pwm.motor", "key": "forward_channel", "value": 1}])
            raise AssertionError("readonly config accepted")
        except ValueError:
            pass
        server = WebSocketServer("127.0.0.1", 0, DEFAULT_SOCKET, DEFAULT_STATIC, config)
        with patch(
            "subprocess.run",
            return_value=subprocess.CompletedProcess([], 0, "a733_chassis_pwm_overlay=needs_reboot\n", ""),
        ):
            saved = json.loads(server._save_config([{"section": "safety", "key": "command_timeout_ms", "value": 1700}]))
        assert saved["apply"] == ["reboot"]
        assert saved["message"] == "a733_chassis_pwm_overlay=needs_reboot"

        claim = '{"steering_calibration_claim":true}'
        steering_save = {"config_save": [{"section": "pwm.steering", "key": "center_us", "value": 1511}]}
        before = config.read_bytes()
        with patch(__name__ + ".daemon_request", return_value="ok motor_enable=1"):
            assert json.loads(server._dispatch(claim, "calibrator"))["status"] == "error"
        idle = "ok motor_enable=0 motor_pwm=0 target_encoder_rate=0 measured_encoder_rate=0.000"
        with patch(__name__ + ".daemon_request", return_value=idle), patch("subprocess.run") as reload:
            assert json.loads(server._dispatch(json.dumps(steering_save), "calibrator"))["status"] == "error"
            assert reload.call_count == 0 and config.read_bytes() == before
            assert json.loads(server._dispatch(claim, "calibrator"))["control_owner"] == 1
            update = steering_save["config_save"][0]
            for invalid in (True, 1499.5, 500, 2500):
                update["value"] = invalid
                assert json.loads(server._dispatch(json.dumps(steering_save), "calibrator"))["status"] == "error"
            assert reload.call_count == 0 and config.read_bytes() == before
            update["value"] = 1511
            done = subprocess.CompletedProcess([], 0, "", "")
            reload.side_effect = [subprocess.CalledProcessError(1, "reinstall"), done]
            assert json.loads(server._dispatch(json.dumps(steering_save), "calibrator"))["status"] == "error"
            assert reload.call_count == 2 and config.read_bytes() == before
            reload.side_effect = None
            reload.return_value = done
            result = json.loads(server._dispatch(json.dumps(steering_save), "calibrator"))
            assert result["status"] == "ok" and result["apply"] == ["reload_kernel"]
            assert "A733_CONFIG_ONLY=1" in reload.call_args.args[0]
            assert config.read_text(encoding="utf-8") == before.decode().replace("center_us = 1500.0", "center_us = 1511")

        camera_env = Path(temp_dir) / "a733-camera.env"
        camera_env.write_text("CAMERA_DEVICE=/dev/video0\nCAMERA_CONTROLS=contrast=24,gamma=140\n", encoding="utf-8")
        assert camera_device(camera_env) == "/dev/video0"
        assert camera_control_values(camera_env) == {"contrast": 24, "gamma": 140}
        write_camera_control_values({"brightness": -20, "contrast": 24}, camera_env)
        assert "CAMERA_CONTROLS=brightness=-20,contrast=24" in camera_env.read_text(encoding="utf-8")
        v4l2 = (
            "                     brightness 0x00980900 (int)    : min=-64 max=64 step=1 default=-20 value=-20\n"
            "                       contrast 0x00980901 (int)    : min=0 max=64 step=1 default=32 value=24\n"
            "        white_balance_automatic 0x0098090c (bool)   : default=1 value=1\n"
        )
        with patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0, v4l2, "")):
            controls = camera_controls(camera_env)
        assert controls[0]["name"] == "brightness"
        assert controls[0]["min"] == -64
        assert controls[1]["saved"] == 24
        with patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0, v4l2, "")) as v4l:
            result = save_camera_controls({"brightness": -10, "contrast": 20}, camera_env)
            assert result["changed"] == 2
            assert v4l.call_count == 3
            assert v4l.call_args_list[1].args[0] == ["v4l2-ctl", "-d", "/dev/video0", "--set-ctrl", "brightness=-10,contrast=20"]
            assert camera_control_values(camera_env) == {"brightness": -10, "contrast": 20}
    server = WebSocketServer("127.0.0.1", 0, DEFAULT_SOCKET, DEFAULT_STATIC, DEFAULT_CONFIG)
    assert json.loads(server._dispatch(json.dumps({"control_claim": True}), "x"))["status"] == "error"
    assert json.loads(server._dispatch(json.dumps({"control_claim": 100, "motor_pwm": 1}), "x"))["status"] == "error"
    with patch(__name__ + ".daemon_request", return_value="ok") as daemon:
        server._claim_control("field", FIELD_CONTROL_PRIORITY)
        assert server._control_state("field")[0]
        assert json.loads(server._dispatch('{"stop":true}', "operator"))["status"] == "ok"
        assert not server._control_state("field")[0]
        assert daemon.call_args_list[0].args[0] == "stop"
        server._claim_control("field", FIELD_CONTROL_PRIORITY)
        server._claim_control("operator", 100)
        server._release_control("operator")
        assert not server._control_state("field")[0]
    with patch(__name__ + ".daemon_request", return_value="ok") as daemon:
        server._claim_control("z", 0)
        assert server._control_state("z")[0]
        server._claim_control("a", 100)
        assert server._control_state("a")[0]
        server._claim_control("b", 100)
        assert not server._control_state("a")[0]
        assert server._control_state("b")[0]
        server._claim_control("c", 200)
        assert server._control_state("c")[0]
        server._claim_control("a", 100)
        assert not server._control_state("a")[0]
        assert server._release_control("c")
        assert server._control_state("a")[0]
        server._claim_control("a", 100)
        assert server._control_state("a")[0]
        assert server._release_control("a")
        assert server._control_state("b")[0]
        assert server._release_control("b")
        assert server._control_state("z")[0]
        daemon.reset_mock()
        assert json.loads(server._dispatch('{"steering":0,"motor_pwm":70}', "z"))["control_owner"] == 1
        server._claim_control("top", 100)
        assert json.loads(server._dispatch('{"steering":0,"motor_pwm":90}', "z"))["control_owner"] == 0
        assert json.loads(server._dispatch('{"steering":0,"motor_pwm":30}', "top"))["control_owner"] == 1
        server._release_control("top")
        assert [call.args[0] for call in daemon.call_args_list] == [
            "drive 0 pwm 70", "stop", "state", "drive 0 pwm 30", "stop",
        ]
    print("self_check=ok")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--socket", type=Path, default=DEFAULT_SOCKET)
    parser.add_argument("--static", type=Path, default=DEFAULT_STATIC)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--lidar-device", type=Path)
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    if args.self_check:
        self_check()
        return
    lidar_device = args.lidar_device
    if lidar_device is None and "a733-lidar-uart-clock" in env_values(Path("/boot/armbianEnv.txt")).get("user_overlays", "").split():
        lidar_device = Path("/dev/ttyS2")
    server = WebSocketServer(args.host, args.port, args.socket, args.static, args.config, lidar_device)

    def stop_server(_signum, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, stop_server)
    try:
        server.serve_forever()
    finally:
        server.lidar_lap.stop()
        server.lidar.close()


if __name__ == "__main__":
    main()
