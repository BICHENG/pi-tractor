import argparse
import base64
import hashlib
import ipaddress
import json
import math
import mmap
import os
import re
import socket
import struct
import threading
import time
import cv2
import numpy as np
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple
from dataclasses import dataclass
from enum import Enum, auto

# --- 1. 领域模型与配置 (SSOT) ---

CONFIG_FILE = Path(__file__).with_name("cvpilot_config.json")
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
DEFAULT_CAMERA_STATE = Path("/run/a733-camera/state.json")
DEFAULT_WS_URL = "ws://127.0.0.1:8766/ws"
DEFAULT_MAX_TARGET_CNT_S = 1000
DEFAULT_TELEMETRY_PORT = 8767
DEFAULT_BEV_RTSP = "rtsp://127.0.0.1:8554/bev"
DEFAULT_BEV_SHM = Path("/dev/shm/a733-bev-frame")
DEFAULT_BEV_STATE_DIR = Path("/run/a733-bev")
FRAME_POLL_SECONDS = 0.005
MIN_FRAME_TIMEOUT_SECONDS = 0.1
FRAME_TIMEOUT_PERIODS = 3
MANUAL_TARGET_TIMEOUT_SECONDS = 0.25

if __package__:
    from .processor import BevRoadProcessor
else:
    from processor import BevRoadProcessor


def load_config() -> dict[str, Any]:
    return json.loads(CONFIG_FILE.read_text(encoding="utf-8")) if CONFIG_FILE.exists() else {}


def config_payload(config: dict[str, Any], **extra: object) -> dict[str, object]:
    return {
        "type": "config",
        "status": "ok",
        "config": {key: value for key, value in config.items() if key != "_ui"},
        "ui": config.get("_ui", {}),
        **extra,
    }


def get_path(data: dict[str, Any], path: str) -> Any:
    value: Any = data
    for part in path.split("."):
        value = value[part]
    return value


def set_path(data: dict[str, Any], path: str, value: Any) -> None:
    node = data
    parts = path.split(".")
    for part in parts[:-1]:
        node = node.setdefault(part, {})
    node[parts[-1]] = value


def coerce_config_value(meta: dict[str, Any], value: Any) -> Any:
    kind = meta.get("type")
    if kind == "number":
        number = float(value)
        if float(meta.get("step", 0)) >= 1 and number.is_integer():
            number = int(number)
        if "min" in meta:
            number = max(float(meta["min"]), number)
        if "max" in meta:
            number = min(float(meta["max"]), number)
        return int(number) if isinstance(number, float) and number.is_integer() else number
    if kind == "boolean":
        if isinstance(value, str):
            return value.lower() in ("1", "true", "yes", "on")
        return bool(value)
    if kind == "select":
        text = str(value)
        if text not in meta.get("options", []):
            raise ValueError("bad option")
        return text
    if kind == "json" and isinstance(value, str):
        return json.loads(value)
    return value


def config_updates(payload: Any) -> tuple[dict[str, Any], int]:
    if not isinstance(payload, dict):
        raise ValueError("config_save must be an object")
    config = load_config()
    ui = config.get("_ui", {})
    changed = 0
    for key, value in payload.items():
        if key not in ui:
            raise ValueError(f"unknown config key: {key}")
        value = coerce_config_value(ui[key], value)
        if get_path(config, key) != value:
            set_path(config, key, value)
            changed += 1
    return config, changed


class DriveState(Enum):
    NORMAL = auto()
    BRAKING = auto()
    PAUSED = auto()
    REVERSING = auto()
    POST_REVERSE_PAUSE = auto()

@dataclass(frozen=True)
class BeaconStrategy:
    target_x_near: float
    target_x_far: float
    target_gamma: float
    base_gain: float
    gain_y_start: float
    gain_y_end: float
    max_steer: float = 1.0

@dataclass(frozen=True)
class ControlProfile:
    name: str
    roi_side: str
    polarity: float
    strategies: Dict[str, BeaconStrategy]
    beacon_gain: float = 1.0
    lane_gain: float = 1.0
    lane_roi_w_ratio: float = 0.25
    lane_roi_h_ratio: float = 0.7
    lane_density_high: float = 0.5
    lane_density_low: float = 0.1
    # 减速区与油门控制
    decel_zone_y_start: float = 0.6
    decel_zone_y_end: float = 0.75
    decel_avoid_thresh: float = 0.8
    decel_warn_thresh: float = 0.5
    # 信标避障增强（共享减速区域）
    beacon_avoid_h_dist_thresh: float = 0.1

# --- 策略实例定义 ---

HSV_RANGES = {
    'RED': [
        (np.array([0, 100, 60]), np.array([5, 255, 255])),
        (np.array([170, 100, 60]), np.array([180, 255, 255]))
    ],
    'GREEN': [
        (np.array([40, 100, 60]), np.array([85, 255, 255]))
    ]
}

PROFILE_CW = ControlProfile(
    name="CW",
    roi_side='RIGHT',
    polarity=-1.0,
    strategies={
        'RED':   BeaconStrategy(target_x_near=0.0, target_x_far=0.25, target_gamma=0.25, base_gain=2.0, gain_y_start=0.1, gain_y_end=0.5),
        'GREEN': BeaconStrategy(target_x_near=1, target_x_far=0.8, target_gamma=0.25, base_gain=4.0, gain_y_start=0, gain_y_end=0)
    },
    beacon_gain=2.0,
    lane_gain=1.0,
    decel_zone_y_start=0.6,
    decel_zone_y_end=0.75,
    decel_avoid_thresh=0.8,
    decel_warn_thresh=0.5,
    beacon_avoid_h_dist_thresh=0.3
)

PROFILE_CCW = ControlProfile(
    name="CCW",
    roi_side='LEFT',
    polarity=1.0,
    strategies={
        'RED':   BeaconStrategy(target_x_near=0.0, target_x_far=0.5, target_gamma=0.25, base_gain=4.0, gain_y_start=0, gain_y_end=0),
        'GREEN': BeaconStrategy(target_x_near=1, target_x_far=0.8, target_gamma=0.25, base_gain=2.0, gain_y_start=0.1, gain_y_end=0.5)
    },
    beacon_gain=2.0,
    lane_gain=1.0,
    decel_zone_y_start=0.6,
    decel_zone_y_end=0.75,
    decel_avoid_thresh=0.8,
    decel_warn_thresh=0.5,
    beacon_avoid_h_dist_thresh=0.3
)


def build_strategy(data: dict[str, Any], fallback: BeaconStrategy) -> BeaconStrategy:
    return BeaconStrategy(
        target_x_near=float(data.get("target_x_near", fallback.target_x_near)),
        target_x_far=float(data.get("target_x_far", fallback.target_x_far)),
        target_gamma=float(data.get("target_gamma", fallback.target_gamma)),
        base_gain=float(data.get("base_gain", fallback.base_gain)),
        gain_y_start=float(data.get("gain_y_start", fallback.gain_y_start)),
        gain_y_end=float(data.get("gain_y_end", fallback.gain_y_end)),
        max_steer=float(data.get("max_steer", fallback.max_steer)),
    )


def build_profile(config: dict[str, Any], name: str, fallback: ControlProfile) -> ControlProfile:
    data = config.get("profiles", {}).get(name, {})
    strategies = {
        color: build_strategy(data.get("strategies", {}).get(color, {}), fallback.strategies[color])
        for color in fallback.strategies
    }
    return ControlProfile(
        name=str(data.get("name", fallback.name)),
        roi_side=str(data.get("roi_side", fallback.roi_side)),
        polarity=float(data.get("polarity", fallback.polarity)),
        strategies=strategies,
        beacon_gain=float(data.get("beacon_gain", fallback.beacon_gain)),
        lane_gain=float(data.get("lane_gain", fallback.lane_gain)),
        lane_roi_w_ratio=float(data.get("lane_roi_w_ratio", fallback.lane_roi_w_ratio)),
        lane_roi_h_ratio=float(data.get("lane_roi_h_ratio", fallback.lane_roi_h_ratio)),
        lane_density_high=float(data.get("lane_density_high", fallback.lane_density_high)),
        lane_density_low=float(data.get("lane_density_low", fallback.lane_density_low)),
        decel_zone_y_start=float(data.get("decel_zone_y_start", fallback.decel_zone_y_start)),
        decel_zone_y_end=float(data.get("decel_zone_y_end", fallback.decel_zone_y_end)),
        decel_avoid_thresh=float(data.get("decel_avoid_thresh", fallback.decel_avoid_thresh)),
        decel_warn_thresh=float(data.get("decel_warn_thresh", fallback.decel_warn_thresh)),
        beacon_avoid_h_dist_thresh=float(data.get("beacon_avoid_h_dist_thresh", fallback.beacon_avoid_h_dist_thresh)),
    )


def build_hsv_ranges(config: dict[str, Any]) -> dict[str, list[tuple[np.ndarray, np.ndarray]]]:
    ranges = config.get("hsv")
    if not isinstance(ranges, dict):
        return HSV_RANGES
    return {
        color: [(np.array(low), np.array(high)) for low, high in pairs]
        for color, pairs in ranges.items()
    }


def profile_processor_config(config: dict[str, Any], name: str) -> dict[str, Any]:
    return config.get("profiles", {}).get(name, {}).get("processor", {})

@dataclass(frozen=True)
class CameraFrame:
    image: np.ndarray
    generation: int
    sequence: int
    # The file's mtime estimates publication after capture and decode.
    published_at_ns: int
    observed_at_ns: int
    observed_mono_ns: int
    max_age_ns: int

    @property
    def valid_until(self) -> float:
        remaining_ns = self.max_age_ns - (self.observed_at_ns - self.published_at_ns)
        return (self.observed_mono_ns + remaining_ns) / 1_000_000_000


class SharedFrameSource:
    def __init__(self, state_file: Path = DEFAULT_CAMERA_STATE):
        self.state_file = state_file
        self.generation = 0
        self._state_stamp = None
        self._last_sequence = -1

    @staticmethod
    def _stamp(stat: os.stat_result) -> tuple[int, int, int, int, int]:
        return stat.st_dev, stat.st_ino, stat.st_ctime_ns, stat.st_mtime_ns, stat.st_size

    def _load_state(self, stat: os.stat_result):
        state = json.loads(self.state_file.read_text())
        width, height = int(state["width"]), int(state["height"])
        fps = float(state.get("fps", 30))
        if min(width, height) <= 0 or width % 2 or height % 2 or not math.isfinite(fps) or fps <= 0:
            raise ValueError("invalid YV12 frame dimensions or rate")
        frame_bytes = width * height * 3 // 2
        if int(state["frame_bytes"]) != frame_bytes or state.get("raw_format", "YV12") != "YV12":
            raise ValueError("invalid YV12 frame format")
        pattern = Path(state["latest_pattern"])
        match = re.fullmatch(r"(.*?)%0?\d*d(.*)", pattern.name)
        if not match:
            raise ValueError("invalid camera frame filename pattern")
        prefix, suffix = match.groups()
        self._filename = re.compile(re.escape(prefix) + r"(\d+)" + re.escape(suffix))
        self._directory = pattern.parent
        self._shape = (height * 3 // 2, width)
        self._frame_bytes = frame_bytes
        self._max_age_ns = int(max(MIN_FRAME_TIMEOUT_SECONDS, FRAME_TIMEOUT_PERIODS / fps) * 1_000_000_000)
        self._state_stamp = self._stamp(stat)
        self._state_mtime_ns = stat.st_mtime_ns
        self._last_sequence = -1
        self.generation += 1

    def _read_frame(self, path: Path, sequence: int) -> CameraFrame | None:
        with path.open("rb") as source:
            before = os.fstat(source.fileno())
            age_ns = time.time_ns() - before.st_mtime_ns
            if (
                before.st_size != self._frame_bytes
                or before.st_mtime_ns < self._state_mtime_ns
                or not 0 <= age_ns < self._max_age_ns
            ):
                return None
            data = source.read(self._frame_bytes + 1)
            if len(data) != self._frame_bytes or self._stamp(os.fstat(source.fileno())) != self._stamp(before):
                return None
        raw = np.frombuffer(data, dtype=np.uint8).reshape(self._shape)
        image = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YV12)
        if self._stamp(self.state_file.stat()) != self._state_stamp:
            return None
        observed_at_ns = time.time_ns()
        observed_mono_ns = time.monotonic_ns()
        if not 0 <= observed_at_ns - before.st_mtime_ns < self._max_age_ns:
            return None
        return CameraFrame(
            image, self.generation, sequence, before.st_mtime_ns,
            observed_at_ns, observed_mono_ns, self._max_age_ns,
        )

    def read(self) -> CameraFrame | None:
        try:
            state = self.state_file.stat()
            if self._stamp(state) != self._state_stamp:
                self._load_state(state)
        except (OSError, KeyError, TypeError, ValueError, OverflowError):
            self._state_stamp = None
            return None
        try:
            candidates = []
            for path in self._directory.iterdir():
                match = self._filename.fullmatch(path.name)
                if match:
                    sequence = int(match[1])
                    if sequence > self._last_sequence:
                        candidates.append((sequence, path))
        except OSError:
            return None
        for sequence, path in sorted(candidates, reverse=True):
            try:
                frame = self._read_frame(path, sequence)
            except (OSError, cv2.error):
                continue
            if frame is not None:
                self._last_sequence = sequence
                return frame
        return None


def json_default(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"{type(value).__name__} is not JSON serializable")


def ws_payload(payload: dict[str, object], masked: bool = False) -> bytes:
    data = json.dumps(payload, separators=(",", ":"), default=json_default).encode("utf-8")
    mask_bit = 0x80 if masked else 0
    if len(data) < 126:
        header = bytes([0x81, mask_bit | len(data)])
    elif len(data) < 65536:
        header = bytes([0x81, mask_bit | 126]) + len(data).to_bytes(2, "big")
    else:
        header = bytes([0x81, mask_bit | 127]) + len(data).to_bytes(8, "big")
    if not masked:
        return header + data
    mask = os.urandom(4)
    return header + mask + bytes(byte ^ mask[index % 4] for index, byte in enumerate(data))


def ws_frame(payload: dict[str, object]) -> bytes:
    return ws_payload(payload, masked=True)


def ws_recv(sock: socket.socket) -> dict[str, object]:
    header = sock.recv(2)
    if len(header) < 2:
        raise RuntimeError("short websocket frame")
    length = header[1] & 0x7F
    if length == 126:
        length = int.from_bytes(sock.recv(2), "big")
    elif length == 127:
        length = int.from_bytes(sock.recv(8), "big")
    mask = sock.recv(4) if header[1] & 0x80 else b""
    data = bytearray()
    while len(data) < length:
        chunk = sock.recv(length - len(data))
        if not chunk:
            raise RuntimeError("closed websocket")
        data.extend(chunk)
    if mask:
        for index, byte in enumerate(data):
            data[index] = byte ^ mask[index % 4]
    return json.loads(data.decode("utf-8"))


class TelemetryWS:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.clients: set[socket.socket] = set()
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.command: dict[str, object] = {}
        self.config_handler = None
        self.server: socket.socket | None = None

    def start(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.host, self.port))
        server.listen(8)
        server.settimeout(0.2)
        self.server = server
        threading.Thread(target=self._accept, args=(server,), daemon=True).start()

    def _accept(self, server: socket.socket):
        while self.server is server:
            try:
                conn, _ = server.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            conn.settimeout(0.2)
            try:
                request = conn.recv(4096).decode("utf-8", "replace")
                key = next((line.split(":", 1)[1].strip() for line in request.splitlines() if line.lower().startswith("sec-websocket-key:")), "")
                if not key:
                    conn.close()
                    continue
                accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
                conn.sendall((
                    "HTTP/1.1 101 Switching Protocols\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
                ).encode("ascii"))
                with self.lock:
                    if self.server is not server:
                        conn.close()
                        return
                    self.clients.add(conn)
                threading.Thread(target=self._recv, args=(conn,), daemon=True).start()
            except OSError:
                conn.close()

    def _recv(self, conn: socket.socket):
        try:
            while True:
                try:
                    data = ws_recv(conn)
                except TimeoutError:
                    continue
                except (OSError, RuntimeError, ValueError):
                    return
                if not isinstance(data, dict):
                    return
                if data.get("config_get") or "config_save" in data:
                    try:
                        reply = self.config_handler(data) if self.config_handler else {
                            "type": "config", "status": "error", "error": "config_unavailable",
                        }
                    except Exception as exc:
                        reply = {"type": "config", "status": "error", "error": str(exc)}
                    try:
                        with self.send_lock:
                            conn.sendall(ws_payload(reply))
                    except OSError:
                        return
                else:
                    data.pop("_manual_received_at", None)
                    if "manual_target_cnt_s" in data:
                        data["_manual_received_at"] = time.monotonic()
                    with self.lock:
                        self.command.update(data)
        finally:
            self._close_client(conn)

    def pop_command(self) -> dict[str, object]:
        with self.lock:
            data, self.command = self.command, {}
        return data

    def has_clients(self) -> bool:
        with self.lock:
            return bool(self.clients)

    def publish(self, payload: dict[str, object]):
        with self.lock:
            clients = tuple(self.clients)
        if not clients:
            return
        frame = ws_payload(payload)
        for conn in clients:
            try:
                with self.send_lock:
                    conn.sendall(frame)
            except OSError:
                self._close_client(conn)

    def _close_client(self, conn: socket.socket):
        with self.lock:
            self.clients.discard(conn)
        try:
            conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        conn.close()

    def stop(self):
        with self.lock:
            server, self.server = self.server, None
            clients = tuple(self.clients)
        if server is not None:
            server.close()
        for conn in clients:
            self._close_client(conn)


class BevStreamer:
    HEADER = struct.Struct("Q")

    def __init__(self, rtsp_url: str, fps: int = 30, shm_path: Path = DEFAULT_BEV_SHM, state_dir: Path = DEFAULT_BEV_STATE_DIR):
        self.rtsp_url = rtsp_url
        self.fps = fps
        shm_path = Path(shm_path)
        self.shm_path = shm_path
        self.state_dir = state_dir
        self.frame_bytes = 0
        self.seq = 0
        self.shm: mmap.mmap | None = None

    def publish(self, frame: np.ndarray):
        if not self.rtsp_url:
            return
        self._start(frame.shape[1], frame.shape[0])
        frame = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2YUV_YV12))
        self.seq += 1
        assert self.shm is not None
        self.shm.seek(self.HEADER.size)
        self.shm.write(memoryview(frame))
        self.shm.seek(0)
        self.shm.write(self.HEADER.pack(self.seq))

    def _start(self, width: int, height: int):
        frame_bytes = width * height * 3 // 2
        if self.shm is not None and self.frame_bytes == frame_bytes:
            return
        if self.shm is not None:
            self.shm.close()
        self.shm_path.parent.mkdir(parents=True, exist_ok=True)
        with self.shm_path.open("wb") as output:
            output.truncate(self.HEADER.size + frame_bytes)
        fd = os.open(self.shm_path, os.O_RDWR)
        try:
            self.shm = mmap.mmap(fd, self.HEADER.size + frame_bytes)
        finally:
            os.close(fd)
        self.frame_bytes = frame_bytes
        self.state_dir.mkdir(parents=True, exist_ok=True)
        state = {
            "width": width,
            "height": height,
            "fps": self.fps,
            "raw_format": "YV12",
            "frame_bytes": frame_bytes,
            "shm_path": str(self.shm_path),
            "header_bytes": self.HEADER.size,
            "rtsp": self.rtsp_url,
            "webrtc": "http://127.0.0.1:8889/bev/",
            "h264_encoder": "omxh264videoenc",
        }
        (self.state_dir / "state.json").write_text(json.dumps(state, separators=(",", ":")))

    def stop(self):
        if self.shm:
            self.shm.close()
            self.shm = None


class PreviewWorker:
    def __init__(self, publish, close):
        self._publish = publish
        self._close = close
        self._ready = threading.Condition()
        self._latest = None
        self._stopped = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def offer(self, frame):
        with self._ready:
            self._latest = frame
            self._ready.notify()

    def _run(self):
        last_error = None
        try:
            while True:
                with self._ready:
                    self._ready.wait_for(lambda: self._stopped or self._latest is not None)
                    if self._stopped:
                        return
                    frame, self._latest = self._latest, None
                try:
                    self._publish(frame)
                    last_error = None
                except (OSError, ValueError, cv2.error) as exc:
                    if str(exc) != last_error:
                        last_error = str(exc)
                        print(f"Preview publish failed: {exc}", flush=True)
        finally:
            self._close()

    def stop(self):
        with self._ready:
            self._stopped = True
            self._latest = None
            self._ready.notify()
        self._thread.join(timeout=1.0)


@dataclass(frozen=True)
class DriveAction:
    steering: float
    speed_percent: float
    target_encoder_rate: float
    expired: bool = False

    @classmethod
    def from_request(cls, steer: float, speed: float, max_rate: float):
        steering = float(np.clip(steer, -1.0, 1.0))
        speed_percent = float(np.clip(speed, -100, 100))
        return cls(steering, speed_percent, speed_percent * max_rate / 100.0)

    def stop_if_expired(self, valid_until: float | None):
        if valid_until is not None and time.monotonic() >= valid_until:
            return DriveAction(0.0, 0.0, 0.0, expired=True)
        return self


class VehicleIO:
    def __init__(self, config: dict[str, Any] | None = None, *, control_priority: int = 0):
        self.sock: Optional[socket.socket] = None
        self.control_priority = control_priority
        self.current_steer = 0.0
        self.current_speed = 0.0
        self.target_speed = 100
        self.next_retry_at = 0.0
        self.state: dict[str, Any] = {}
        self.command_feedback: dict[str, Any] | None = None
        self.command_sent_ns: int | None = None
        self.command_ack_ns: int | None = None
        self._loopback = False
        self.apply_config(config or load_config())

    def apply_config(self, config: dict[str, Any]) -> None:
        self.config = dict(config.get("chassis", config))
        self.target_speed = float(self.config.get("auto_speed_percent", self.target_speed))

    def _connect(self):
        url = self.config.get("websocket_url", DEFAULT_WS_URL)
        host_port, path = url.removeprefix("ws://").split("/", 1)
        host, port = (host_port.split(":", 1) + ["80"])[:2]
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        sock = socket.create_connection((host, int(port)), timeout=0.5)
        try:
            sock.settimeout(0.5)
            sock.sendall((
                f"GET /{path} HTTP/1.1\r\n"
                f"Host: {host}:{port}\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode("ascii"))
            header = b""
            while b"\r\n\r\n" not in header:
                part = sock.recv(4096)
                if not part:
                    raise ConnectionError("closed during chassis websocket handshake")
                header += part
            expected = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest())
            if expected not in header:
                raise RuntimeError("bad websocket accept")
            sock.settimeout(0.2)
            sock.sendall(ws_frame({"control_claim": self.control_priority}))
            self.state = ws_recv(sock)
            self._loopback = ipaddress.ip_address(sock.getpeername()[0]).is_loopback
        except Exception:
            sock.close()
            raise
        self.sock = sock

    def stop(self):
        if self.sock:
            self.sock.close()
            self.sock = None
        self._loopback = False

    def target_action(self, steer: float, speed: float) -> DriveAction:
        return DriveAction.from_request(
            steer, speed, float(self.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S)),
        )

    def set_control(self, steer: float, speed: float, *, valid_until: float | None = None) -> DriveAction:
        command = self.target_action(steer, speed).stop_if_expired(valid_until)
        self.command_feedback = None
        self.command_sent_ns = self.command_ack_ns = None
        try:
            if self.sock is None:
                if time.monotonic() < self.next_retry_at:
                    return command
                self._connect()
            command = command.stop_if_expired(valid_until)
            assert self.sock is not None
            message = {
                "steering": command.steering, "target_encoder_rate": command.target_encoder_rate,
            }
            if (
                self._loopback and valid_until is not None and not command.expired
                and (command.steering or command.target_encoder_rate)
            ):
                # Compare the deadline in the chassis process only on the same host.
                message["drive_deadline_monotonic_ns"] = int(valid_until * 1_000_000_000)
            frame = ws_frame(message)
            self.command_sent_ns = time.monotonic_ns()
            self.sock.sendall(frame)
            self.state = ws_recv(self.sock)
            self.command_ack_ns = time.monotonic_ns()
            if self.state.get("status") == "error" and self.state.get("error") == "err expired_drive":
                command = DriveAction(0.0, 0.0, 0.0, expired=True)
            elif not command.expired and self.state.get("status") == "ok" and self.state.get("control_owner"):
                self.command_feedback = self.state
        except Exception:
            self.stop()
            self.next_retry_at = time.monotonic() + 1
        finally:
            self.current_steer = command.steering
            self.current_speed = command.speed_percent
        return command


@dataclass(frozen=True)
class StepResult:
    actions: tuple[DriveAction, ...]
    now: float
    pilot_mode: str
    profile: str
    manual_target_cnt_s: float
    drive_state: str
    throttle: float
    obstacle_risk: bool
    obstacle_hits: int
    accepted: bool
    feedback: dict[str, Any] | None
    config: dict[str, Any] | None


@dataclass(frozen=True)
class PreviewFrame:
    features: dict[str, np.ndarray]
    debug: dict[str, Any]
    profile: ControlProfile
    frame_view: str
    mask_geometry: tuple[float, float, int]
    drive_state: str
    speed: float
    target_speed: float
    steer: float
    throttle: float
    pilot_mode: str
    manual_target_cnt_s: float

# --- 3. 核心自动驾驶逻辑 (Autopilot) ---
class Autopilot:
    def __init__(
        self, camera_state: Path, profile: ControlProfile,
        telemetry: TelemetryWS | None = None, bev_stream: BevStreamer | None = None,
        *, on_frame: Callable[[CameraFrame, StepResult], None] | None = None,
        on_event: Callable[[str, float], None] | None = None,
    ):
        self.cap = SharedFrameSource(camera_state)
        self.config = load_config()
        self.profile_name = profile.name.lower()
        self.processor = BevRoadProcessor(profile_processor_config(self.config, self.profile_name))
        self.processors = {self.profile_name: self.processor}
        self.profile = profile
        self.profiles = {"cw": PROFILE_CW, "ccw": PROFILE_CCW}
        self.io = VehicleIO(self.config)
        self.telemetry = telemetry
        self.bev_stream = bev_stream
        self.on_frame = on_frame
        self.on_event = on_event
        self._preview: PreviewWorker | None = None
        self._cycle_lock = threading.Lock()
        self._config_lock = threading.Lock()
        self._next_stale_stop: float | None = None
        self.pilot_mode = "semi"
        self.manual_target_cnt_s = 0.0
        self.manual_target_expires_at: float | None = None
        self.bev_view = "bev"
        self.aux_button_seq = None
        self.aux_sensor_done_seq = None

        self.drive_state = DriveState.NORMAL
        self.state_start_time = 0.0
        self.obs_hits_counter = 0

        self.emergency_cfg = {
            'brake_duration': 0.1,
            'pause_duration': 0.2,
            'reverse_duration': 0.4,
            'reverse_speed': -100,
            'min_hits': 3,
            'beacon_bottom_limit': 0.7,
            'beacon_center_width': 0.4,
            'decel_reverse_enabled': True,
            'beacon_bottom_reverse_enabled': True,
            'beacon_out_reverse_enabled': True
        }
        self.beacon_cfg = {"min_area": 800, "solidity_threshold": 0.5, "max_aspect_ratio": 2.5}
        self.hsv_ranges = HSV_RANGES
        self.apply_config(self.config)
        if self.telemetry is not None:
            self.telemetry.config_handler = self._config_request

    def _send_control(self, steer: float, speed: float, *, valid_until: float | None = None) -> DriveAction:
        command = (
            self.io.set_control(steer, speed) if valid_until is None
            else self.io.set_control(steer, speed, valid_until=valid_until)
        )
        if isinstance(command, DriveAction):
            return command
        return DriveAction.from_request(
            steer, speed, float(self.io.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S)),
        )

    def reset_drive(self, *, now: float | None = None):
        self.pilot_mode = "semi"
        self.manual_target_cnt_s = 0.0
        self.manual_target_expires_at = None
        self.drive_state = DriveState.NORMAL
        self.obs_hits_counter = 0
        self._send_control(0.0, 0.0)
        if self.on_event is not None:
            self.on_event("reset_drive", time.monotonic() if now is None else now)

    def _mark_stale(self, now: float):
        first = self._next_stale_stop is None
        self.drive_state = DriveState.NORMAL
        self.state_start_time = now
        self.obs_hits_counter = 0
        self._next_stale_stop = now + MIN_FRAME_TIMEOUT_SECONDS
        if first and self.on_event is not None:
            self.on_event("stale_stop", now)

    def stop_for_stale_frame(self, *, now: float | None = None) -> DriveAction | None:
        now = time.monotonic() if now is None else now
        if self._next_stale_stop is not None and now < self._next_stale_stop:
            return None
        command = self._send_control(0.0, 0.0)
        self._mark_stale(now)
        return command

    def set_profile(self, name: str):
        self.profile_name = name
        self.profile = self.profiles.get(name, self.profile)
        self.processor = self.processors.get(name, self.processor)

    def apply_config(self, config: dict[str, Any]) -> None:
        emergency_cfg = {**self.emergency_cfg, **config.get("emergency", {})}
        beacon_cfg = {**self.beacon_cfg, **config.get("beacon", {})}
        hsv_ranges = build_hsv_ranges(config)
        profiles = {
            "cw": build_profile(config, "cw", PROFILE_CW),
            "ccw": build_profile(config, "ccw", PROFILE_CCW),
        }
        processors = {
            name: BevRoadProcessor(profile_processor_config(config, name))
            for name in profiles
        }
        with self._cycle_lock:
            self.config = config
            self.io.apply_config(config)
            self.emergency_cfg = emergency_cfg
            self.beacon_cfg = beacon_cfg
            self.hsv_ranges = hsv_ranges
            self.profiles = profiles
            self.processors = processors
            self.profile = profiles.get(self.profile_name, self.profile)
            self.processor = processors.get(self.profile_name, self.processor)

    def _config_request(self, data: dict[str, object]) -> dict[str, object]:
        with self._config_lock:
            if data.get("config_get"):
                return config_payload(self.config)
            config, changed = config_updates(data.get("config_save"))
            if changed:
                self.apply_config(config)
                CONFIG_FILE.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return config_payload(self.config, changed=changed, apply=["hot"])

    def _preview_frame(self, features: dict[str, np.ndarray], debug: dict, throttle: float) -> PreviewFrame:
        return PreviewFrame(
            features, debug, self.profile, self.bev_view,
            (self.processor.far_mask_ratio, self.processor.near_mask_ratio, self.processor.border_thickness_px),
            self.drive_state.name, self.io.current_speed, self.io.target_speed, self.io.current_steer,
            throttle, self.pilot_mode, self.manual_target_cnt_s,
        )

    @staticmethod
    def _overlay_payload(frame: PreviewFrame) -> dict:
        h, w = frame.features["road_mask"].shape
        debug = frame.debug
        signals = debug['signals']
        nearest = signals.get('nearest_beacon')
        far_ratio, near_ratio, border = frame.mask_geometry
        far_h, near_y = int(h * far_ratio), int(h * near_ratio)
        regions = {
            **debug.get('regions', {}),
            'far_mask': {'label': '远端遮罩', 'rect': (0, 0, w, far_h)},
            'near_mask': {'label': '近端遮罩', 'rect': (0, near_y, w, h - near_y)},
            'border_mask': {'label': '边框遮罩', 'px': border},
        }
        curves = []
        for color_name, strategy in frame.profile.strategies.items():
            curves.append({
                'color': color_name,
                'points': [
                    [int((strategy.target_x_far + (strategy.target_x_near - strategy.target_x_far) * np.power(y / h, strategy.target_gamma)) * w), y]
                    for y in range(0, h, 5)
                ],
            })
        return {
            'type': 'telemetry',
            'w': w,
            'h': h,
            'profile': frame.profile.name,
            'drive_state': frame.drive_state,
            'speed': frame.speed,
            'target_speed': frame.target_speed,
            'steer': frame.steer,
            'throttle': frame.throttle,
            'decel_zone': debug['decel_zone'],
            'lane': debug['lane'],
            'regions': regions,
            'targets': debug['targets'],
            'curves': curves,
            'nearest': [nearest['center_x'], nearest['center_y']] if nearest else None,
            'beacon_h_dist_thresh': frame.profile.beacon_avoid_h_dist_thresh,
            'signals': {key: value for key, value in signals.items() if key != 'nearest_beacon'},
            'pilot_mode': frame.pilot_mode,
            'manual_target_cnt_s': frame.manual_target_cnt_s,
            'bev_view': frame.frame_view,
        }

    def _publish_preview(self, frame: PreviewFrame):
        if self.bev_stream is not None and self.bev_stream.rtsp_url:
            self.bev_stream.publish(self._display_frame(frame.features, frame.frame_view))
        if self.telemetry is not None and self.telemetry.has_clients():
            self.telemetry.publish(self._overlay_payload(frame))

    def _apply_command(self, *, now: float | None = None):
        now = time.monotonic() if now is None else now
        cmd = self.telemetry.pop_command() if self.telemetry is not None else {}
        had_manual_target = self.manual_target_cnt_s != 0.0
        if "pilot_mode" in cmd:
            self.pilot_mode = "auto" if cmd["pilot_mode"] == "auto" else "semi"
        if cmd.get("profile") in ("cw", "ccw"):
            self.set_profile(str(cmd["profile"]))
        if "manual_target_cnt_s" in cmd:
            limit = float(self.io.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S))
            try:
                requested = float(cmd["manual_target_cnt_s"])
            except (TypeError, ValueError, OverflowError):
                requested = 0.0
            self.manual_target_cnt_s = float(np.clip(requested, -limit, limit)) if math.isfinite(requested) else 0.0
            received_at = float(cmd.get("_manual_received_at", now))
            self.manual_target_expires_at = received_at + MANUAL_TARGET_TIMEOUT_SECONDS
        if self.manual_target_expires_at is not None and now >= self.manual_target_expires_at:
            self.manual_target_cnt_s = 0.0
            self.manual_target_expires_at = None
        if had_manual_target and self.manual_target_cnt_s == 0.0 and self.pilot_mode == "semi":
            self.reset_drive(now=now)
        if cmd.get("bev_view") in ("bev", "saturation", "sobel", "mask"):
            self.bev_view = str(cmd["bev_view"])
        self._apply_aux(now=now)

    def _apply_aux(self, *, now: float | None = None):
        button_seq = self.io.state.get("aux_button_seq")
        sensor_seq = self.io.state.get("aux_sensor_done_seq")
        if button_seq is not None and self.aux_button_seq is not None and button_seq != self.aux_button_seq:
            event = self.io.state.get("aux_button_event")
            if event == "short":
                self.set_profile("cw")
                self.pilot_mode = "auto"
            elif event == "long":
                self.set_profile("ccw")
                self.pilot_mode = "auto"
            elif event == "reset":
                self.reset_drive(now=now)
        if sensor_seq is not None and self.aux_sensor_done_seq is not None and sensor_seq != self.aux_sensor_done_seq:
            self.reset_drive(now=now)
        self.aux_button_seq = button_seq
        self.aux_sensor_done_seq = sensor_seq

    @staticmethod
    def _display_frame(features: dict[str, np.ndarray], view: str) -> np.ndarray:
        if view == "saturation":
            return cv2.cvtColor(np.clip(features["saturation"], 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        if view == "sobel":
            sobel = cv2.normalize(features["sobel_norm"], None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            return cv2.cvtColor(sobel, cv2.COLOR_GRAY2BGR)
        if view == "mask":
            return cv2.cvtColor(features["road_mask"], cv2.COLOR_GRAY2BGR)
        return features["bev_bgr"]

    def _process_vision_layer(self, frame: np.ndarray) -> tuple[dict[str, np.ndarray], np.ndarray]:
        features = self.processor.process(frame)
        dist_map = cv2.bitwise_not(features["road_mask"])
        return features, dist_map

    def _find_beacons(self, hsv_image: np.ndarray) -> List[Dict[str, Any]]:
        detected_targets = []
        h, w = hsv_image.shape[:2]
        min_area = float(self.beacon_cfg.get("min_area", 800))
        solidity_threshold = float(self.beacon_cfg.get("solidity_threshold", 0.5))
        max_aspect_ratio = float(self.beacon_cfg.get("max_aspect_ratio", 2.5))

        for color_name, ranges in self.hsv_ranges.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for lower, upper in ranges:
                mask |= cv2.inRange(hsv_image, lower, upper)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < min_area: continue
                x, y, bw, bh = cv2.boundingRect(cnt)

                if not (solidity_threshold < area/ (bw * bh) < 1): continue

                aspect_ratio = bw / float(bh)
                if aspect_ratio >= max_aspect_ratio: continue

                M = cv2.moments(cnt)
                if M["m00"] != 0:
                    detected_targets.append({
                        'color': color_name,
                        'center_x': int(M["m10"]/M["m00"]),
                        'center_y': int(M["m01"]/M["m00"]),
                        'bbox': (x, y, bw, bh),
                        'area': area
                    })
        return detected_targets

    def _calculate_control_signals(self, dist_map: np.ndarray, targets: List[Dict]) -> Tuple[float, float, bool, Dict]:
        h, w = dist_map.shape
        debug_info = {'targets': [], 'lane': None, 'signals': {}, 'decel_zone': {}, 'regions': {}}
        em = self.emergency_cfg
        p = self.profile
        reverse_risk = False

        # --- 1. 减速区与油门控制 ---
        y_start_px = int(h * p.decel_zone_y_start)
        y_end_px = int(h * p.decel_zone_y_end)
        decel_roi = dist_map[y_start_px:y_end_px, :]

        decel_density = cv2.countNonZero(decel_roi) / max(1, decel_roi.size)

        if decel_density > p.decel_avoid_thresh:
            reverse_risk = bool(em.get('decel_reverse_enabled', True))
            throttle_factor = 0.0
            zone_state = 'AVOID'
        elif decel_density > p.decel_warn_thresh:
            throttle_factor = 1.0 - (decel_density - p.decel_warn_thresh) / (p.decel_avoid_thresh - p.decel_warn_thresh)
            zone_state = 'DECEL'
        else:
            throttle_factor = 1.0
            zone_state = 'NORMAL'

        debug_info['decel_zone'] = {
            'rect': (0, y_start_px, w, y_end_px - y_start_px),
            'density': decel_density,
            'throttle_factor': throttle_factor,
            'state': zone_state
        }
        bottom_y = int(h * float(em['beacon_bottom_limit']))
        bottom_w = int(w * float(em['beacon_center_width']))
        bottom_x = int((w - bottom_w) / 2)
        debug_info['regions'] = {
            'beacon_zone': {'label': '信标判断区', 'rect': (0, y_start_px, w, y_end_px - y_start_px)},
            'bottom_obstacle': {'label': '底部避障区', 'rect': (bottom_x, bottom_y, bottom_w, h - bottom_y)},
        }

        # --- 2. 信标策略：最近优先 (Nearest Beacon Priority) ---
        beacon_steer = 0.0
        nearest_beacon = None
        beacon_out_of_range = False

        # 选择面积最大（最近）的信标
        for t in targets:
            # 避障检测
            is_bottom_center = (t['center_y'] > h * em['beacon_bottom_limit']) and \
                               (abs(t['center_x'] - w/2) < w * em['beacon_center_width'] / 2)
            reverse_risk |= bool(em.get('beacon_bottom_reverse_enabled', True)) and is_bottom_center
            t['bottom_obstacle'] = bool(is_bottom_center)

            strategy = self.profile.strategies.get(t['color'])
            if not strategy: continue

            y_ratio = t['center_y'] / h
            gamma_ratio = np.power(y_ratio, strategy.target_gamma)
            target_x = strategy.target_x_far + (strategy.target_x_near - strategy.target_x_far) * gamma_ratio
            error_x = target_x - (t['center_x'] / w)
            h_dist = abs(error_x)

            roi_y1 = p.decel_zone_y_start
            roi_y2 = p.decel_zone_y_end
            t['in_roi'] = roi_y1 <= y_ratio <= roi_y2
            t['h_dist'] = h_dist
            steer_allowed = h_dist <= p.beacon_avoid_h_dist_thresh
            if t['in_roi'] and not steer_allowed:
                reverse_risk |= bool(em.get('beacon_out_reverse_enabled', True))
                beacon_out_of_range = True

            gain = 0.0
            if not steer_allowed:
                gain = 0.0
            elif y_ratio >= strategy.gain_y_end:
                gain = strategy.base_gain
            elif y_ratio >= strategy.gain_y_start:
                denominator = strategy.gain_y_end - strategy.gain_y_start
                if denominator > 0:
                    gain = strategy.base_gain * ((y_ratio - strategy.gain_y_start) / denominator)

            steer_force = np.clip(-error_x * gain, -strategy.max_steer, strategy.max_steer)

            t_info = {**t, 'steer_force': steer_force, 'target_x': target_x, 'steer_allowed': steer_allowed}
            debug_info['targets'].append(t_info)

            # 选择面积最大的信标作为主导信标
            if nearest_beacon is None or t['area'] > nearest_beacon['area']:
                nearest_beacon = t_info
                beacon_steer = steer_force

        # --- 3. 车道保持策略 (Lane Strategy) ---
        lane_w = int(w * self.profile.lane_roi_w_ratio)
        lane_h = int(h * self.profile.lane_roi_h_ratio)
        lane_x_start = (w - lane_w) if self.profile.roi_side == 'RIGHT' else 0
        lane_roi = dist_map[h - lane_h:, lane_x_start : lane_x_start + lane_w]

        lane_density = cv2.countNonZero(lane_roi) / max(1, lane_roi.size)

        lane_low = self.profile.lane_density_low
        lane_high = self.profile.lane_density_high
        lane_steer = 0.0
        if lane_density > lane_high:
            lane_steer = 1.0 * self.profile.polarity
        elif lane_density < lane_low:
            lane_steer = -1.0 * self.profile.polarity
        else:
            norm_val = (lane_density - lane_low) / (lane_high - lane_low)
            lane_steer = (2.0 * norm_val - 1.0) * self.profile.polarity
        lane_level = float(np.clip((lane_density - lane_low) / max(1e-6, lane_high - lane_low), 0.0, 1.0))

        debug_info['lane'] = {
            'rect': (lane_x_start, h - lane_h, lane_w, lane_h),
            'density': lane_density,
            'density_low': lane_low,
            'density_high': lane_high,
            'level': lane_level,
        }

        # --- 4. 转向合成 ---
        final_steer = np.clip(
            self.profile.beacon_gain * beacon_steer + self.profile.lane_gain * lane_steer,
            -1.0, 1.0
        )

        # 记录信号数据用于可视化
        debug_info['signals'] = {
            'beacon_val': beacon_steer,
            'beacon_gain': self.profile.beacon_gain,
            'lane_val': lane_steer,
            'lane_gain': self.profile.lane_gain,
            'final_val': final_steer,
            'nearest_beacon': nearest_beacon,
            'beacon_out_of_range': beacon_out_of_range,
        }

        return final_steer, throttle_factor, reverse_risk, debug_info

    def _drive_requests(self, steering: float, throttle: float, risk: bool, now: float) -> list[tuple[float, float]]:
        speed = self.io.target_speed
        if self.pilot_mode == "semi":
            if not self.manual_target_cnt_s:
                self.drive_state = DriveState.NORMAL
                self.obs_hits_counter = 0
                return [(0.0, 0.0)]
            max_rate = float(self.io.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S))
            speed = self.manual_target_cnt_s * 100.0 / max_rate
        self.obs_hits_counter = self.obs_hits_counter + 1 if risk else 0
        emergency = self.emergency_cfg
        elapsed = now - self.state_start_time
        match self.drive_state:
            case DriveState.NORMAL:
                if self.obs_hits_counter >= emergency['min_hits']:
                    self.drive_state = DriveState.BRAKING
                    self.state_start_time = now
                    print("EMERGENCY: Obstacle Detected -> BRAKING")
                    return [(0.0, emergency['reverse_speed'])]
                return [(steering, speed * throttle)]
            case DriveState.BRAKING:
                if elapsed <= emergency['brake_duration']:
                    # The chassis watchdog may expire before a timed maneuver is complete.
                    return [(0.0, emergency['reverse_speed'])]
                self.drive_state = DriveState.PAUSED
                self.state_start_time = now
                print("BRAKING -> PAUSED (Steering Reset)")
                return [(0.0, 0.0)]
            case DriveState.PAUSED if elapsed > emergency['pause_duration']:
                self.drive_state = DriveState.REVERSING
                self.state_start_time = now
                print("PAUSED -> REVERSING")
                return [(0.0, emergency['reverse_speed'])]
            case DriveState.REVERSING:
                if elapsed <= emergency['reverse_duration']:
                    return [(0.0, emergency['reverse_speed'])]
                self.drive_state = DriveState.POST_REVERSE_PAUSE
                self.state_start_time = now
                print("REVERSING -> POST_REVERSE_PAUSE (Steering Reset)")
                return [(steering, 0.0)]
            case DriveState.POST_REVERSE_PAUSE:
                if elapsed > emergency['pause_duration']:
                    self.drive_state = DriveState.NORMAL
                    self.obs_hits_counter = 0
                    print("POST_REVERSE_PAUSE -> NORMAL (Recovery Complete)")
                    return [(steering, speed * throttle)]
                return [(steering, 0.0)]
            case _:
                return []

    def _step_result(self, actions, now, throttle, risk, accepted) -> StepResult:
        recording = self.on_frame is not None
        feedback = getattr(self.io, "command_feedback", None) if recording and accepted and actions else None
        return StepResult(
            tuple(actions), now, self.pilot_mode, self.profile_name, self.manual_target_cnt_s,
            self.drive_state.name, float(throttle), bool(risk), self.obs_hits_counter, accepted,
            dict(feedback) if feedback is not None else None, self.config if recording else None,
        )

    def step(self, image: np.ndarray, *, now: float | None = None, valid_until: float | None = None) -> StepResult:
        """Process one frame using the live control path. Use monotonic seconds for now."""
        now = time.monotonic() if now is None else now
        with self._cycle_lock:
            self._apply_command(now=now)
            if self.pilot_mode == "semi" and self.manual_target_cnt_s and self.manual_target_expires_at is not None:
                valid_until = self.manual_target_expires_at if valid_until is None else min(valid_until, self.manual_target_expires_at)
            if valid_until is not None and time.monotonic() >= valid_until:
                stopped = self.stop_for_stale_frame(now=now)
                return self._step_result([stopped] if stopped is not None else [], now, 0.0, False, False)

            features, dist_map = self._process_vision_layer(image)
            targets = self._find_beacons(features["bev_hsv"])
            steer, throttle, risk, debug = self._calculate_control_signals(dist_map, targets)
            if valid_until is not None and time.monotonic() >= valid_until:
                stopped = self.stop_for_stale_frame(now=now)
                return self._step_result([stopped] if stopped is not None else [], now, 0.0, False, False)

            actions = []
            for steering, speed in self._drive_requests(steer, throttle, risk, now):
                action = self._send_control(steering, speed, valid_until=valid_until)
                actions.append(action)
                if action.expired:
                    self._mark_stale(now)
                    return self._step_result(actions, now, 0.0, False, False)

            self._next_stale_stop = None
            if self._preview is not None:
                self._preview.offer(self._preview_frame(features, debug, throttle))
            return self._step_result(actions, now, throttle, risk, True)

    def run(self):
        print(f"System Start. Initial Mode: {self.profile.name}")
        if self.telemetry is not None or self.bev_stream is not None:
            close = self.bev_stream.stop if self.bev_stream is not None else lambda: None
            self._preview = PreviewWorker(self._publish_preview, close)
        deadline = 0.0
        try:
            while True:
                frame = self.cap.read()
                if frame is not None:
                    deadline = frame.valid_until
                    result = self.step(frame.image, valid_until=deadline)
                    if self.on_frame is not None:
                        self.on_frame(frame, result)
                    continue
                now = time.monotonic()
                with self._cycle_lock:
                    self._apply_command(now=now)
                    if now >= deadline:
                        self.stop_for_stale_frame(now=now)
                time.sleep(FRAME_POLL_SECONDS)
        finally:
            self.io.stop()
            if self.telemetry is not None:
                self.telemetry.stop()
            if self._preview is not None:
                self._preview.stop()
                self._preview = None

def self_check():
    import tempfile
    from unittest.mock import patch

    pilot = Autopilot(Path("missing"), PROFILE_CW, TelemetryWS("127.0.0.1", 0), BevStreamer(""))
    cfg = load_config()
    assert pilot.pilot_mode == "semi" and pilot.profile.name == "CW"
    with tempfile.TemporaryDirectory() as tmpdir:
        config_file = Path(tmpdir) / "cvpilot_config.json"
        config_file.write_text(json.dumps(cfg, ensure_ascii=False), encoding="utf-8")
        with patch(__name__ + ".CONFIG_FILE", config_file):
            before = config_file.read_text(encoding="utf-8")
            reply = pilot._config_request({"config_save": {"profiles.cw.processor.far_mask_ratio": 2}})
            assert reply["status"] == "ok" and reply["changed"] == 1
            saved_config = json.loads(config_file.read_text(encoding="utf-8"))
            assert saved_config["profiles"]["cw"]["processor"]["far_mask_ratio"] == 1
            assert saved_config["profiles"]["cw"]["processor"]["natural_bev_top_pinch"] == cfg["profiles"]["cw"]["processor"]["natural_bev_top_pinch"]
            reply = pilot._config_request({"config_save": {"profiles.cw.processor.natural_bev_top_pinch": 9}})
            assert reply["status"] == "ok"
            saved_config = json.loads(config_file.read_text(encoding="utf-8"))
            assert saved_config["profiles"]["cw"]["processor"]["natural_bev_top_pinch"] == 0.45
            try:
                pilot._config_request({"config_save": {"profiles.cw.processor.bev_src_points": [[0, 0]]}})
                raise AssertionError("bad BEV points accepted")
            except cv2.error:
                assert config_file.read_text(encoding="utf-8") != before
                assert json.loads(config_file.read_text(encoding="utf-8"))["profiles"]["cw"]["processor"]["bev_src_points"] == cfg["profiles"]["cw"]["processor"]["bev_src_points"]
    a, b = socket.socketpair()
    try:
        a.sendall(ws_frame({"pilot_mode": "auto", "manual_target_cnt_s": 123}))
        assert ws_recv(b)["manual_target_cnt_s"] == 123
    finally:
        a.close()
        b.close()
    with pilot.telemetry.lock:
        pilot.telemetry.command.update({"pilot_mode": "auto", "manual_target_cnt_s": 999999})
    pilot._apply_command()
    assert pilot.pilot_mode == "auto" and pilot.manual_target_cnt_s == float(pilot.io.config.get("max_target_cnt_s", DEFAULT_MAX_TARGET_CNT_S))
    with pilot.telemetry.lock:
        pilot.telemetry.command.update({"profile": "ccw", "pilot_mode": "semi"})
    pilot._apply_command()
    assert pilot.pilot_mode == "semi" and pilot.profile.name == "CCW"
    with pilot.telemetry.lock:
        pilot.telemetry.command.update({"profile": "cw"})
    pilot._apply_command()
    assert pilot.pilot_mode == "semi" and pilot.profile.name == "CW"
    pilot.io.state = {"aux_button_seq": 0, "aux_sensor_done_seq": 0}
    pilot._apply_command()
    pilot.io.state = {"aux_button_seq": 1, "aux_button_event": "short", "aux_sensor_done_seq": 0}
    pilot._apply_command()
    assert pilot.pilot_mode == "auto" and pilot.profile.name == "CW"
    assert pilot.processor.far_mask_ratio == float(pilot.config["profiles"]["cw"]["processor"]["far_mask_ratio"])
    pilot.io.state = {"aux_button_seq": 2, "aux_button_event": "long", "aux_sensor_done_seq": 0}
    pilot._apply_command()
    assert pilot.profile.name == "CCW"
    assert pilot.processor.far_mask_ratio == float(pilot.config["profiles"]["ccw"]["processor"]["far_mask_ratio"])
    pilot.io.state = {"aux_button_seq": 2, "aux_sensor_done_seq": 1}
    pilot._apply_command()
    assert pilot.pilot_mode == "semi"
    pilot.manual_target_cnt_s = 456
    pilot.drive_state = DriveState.REVERSING
    pilot.io.next_retry_at = time.time() + 100
    pilot.io.state = {"aux_button_seq": 2, "aux_sensor_done_seq": 2}
    pilot._apply_command()
    assert pilot.pilot_mode == "semi" and pilot.manual_target_cnt_s == 0.0 and pilot.drive_state == DriveState.NORMAL
    assert pilot.io.current_steer == 0.0 and pilot.io.current_speed == 0.0
    pilot.manual_target_cnt_s = 123
    pilot.drive_state = DriveState.BRAKING
    pilot.io.next_retry_at = time.time() + 100
    pilot.io.state = {"aux_button_seq": 3, "aux_button_event": "reset", "aux_sensor_done_seq": 2}
    pilot._apply_command()
    assert pilot.pilot_mode == "semi" and pilot.manual_target_cnt_s == 0.0 and pilot.drive_state == DriveState.NORMAL
    assert pilot.io.current_steer == 0.0 and pilot.io.current_speed == 0.0
    for tick in range(6):
        assert pilot._drive_requests(0.2, 0.0, True, 1.0 + tick / 30) == [(0.0, 0.0)]
    with pilot.telemetry.lock:
        pilot.telemetry.command.update({"manual_target_cnt_s": 500, "_manual_received_at": 2.0})
    pilot._apply_command(now=2.1)
    assert pilot.manual_target_cnt_s == 500
    pilot.drive_state = DriveState.REVERSING
    pilot._apply_command(now=2.25)
    assert pilot.manual_target_cnt_s == 0 and pilot.drive_state == DriveState.NORMAL
    assert pilot._drive_requests(0.2, 0.0, True, 2.25) == [(0.0, 0.0)]
    frame = np.zeros((120, 160, 3), dtype=np.uint8)
    assert pilot.processors["ccw"].natural_bev_top_pinch == 0
    base_features, base_dist = pilot._process_vision_layer(frame)
    base = base_features["bev_bgr"]
    natural = BevRoadProcessor({**profile_processor_config(pilot.config, "cw"), "natural_bev_top_pinch": 0.25}).process(frame)
    assert natural["bev_bgr"].shape == base.shape
    rect_cfg = {
        "normalized_frame_size": [512, 512],
        "bev_canvas_size": [512, 512],
        "bev_src_points": [[0, 0], [0, 511], [511, 511], [511, 0]],
        "bev_dst_points": [[0, 0], [0, 511], [511, 511], [511, 0]],
        "natural_bev_top_pinch": 0.25,
    }
    _, rect_y = cv2.convertMaps(*BevRoadProcessor(rect_cfg).bev_remap, cv2.CV_32FC1)
    center = rect_y[:, rect_y.shape[1] // 2]
    assert center[100] - center[0] < center[-1] - center[-101]
    for name in ("bev", "saturation", "sobel", "mask"):
        with pilot.telemetry.lock:
            pilot.telemetry.command.update({"bev_view": name})
        pilot._apply_command()
        features, dist_map = pilot._process_vision_layer(frame)
        processed, display = features["bev_bgr"], pilot._display_frame(features, pilot.bev_view)
        assert pilot.bev_view == name
        assert processed.shape == display.shape == (*base.shape[:2], 3)
        assert np.array_equal(processed, base)
        assert dist_map.shape == base_dist.shape
    p = pilot.profile
    saved_emergency = pilot.emergency_cfg
    reverse_on = {
        **saved_emergency,
        "decel_reverse_enabled": True,
        "beacon_bottom_reverse_enabled": True,
        "beacon_out_reverse_enabled": True,
    }
    pilot.emergency_cfg = reverse_on
    for density, expected in (
        (p.decel_warn_thresh / 2.0, "NORMAL"),
        ((p.decel_warn_thresh + p.decel_avoid_thresh) / 2.0, "DECEL"),
        ((p.decel_avoid_thresh + 1.0) / 2.0, "AVOID"),
    ):
        mask = np.zeros((100, 100), dtype=np.uint8)
        y1 = int(mask.shape[0] * p.decel_zone_y_start)
        y2 = int(mask.shape[0] * p.decel_zone_y_end)
        roi = mask[y1:y2, :]
        roi.flat[: int(roi.size * density)] = 255
        _, _, risk, debug = pilot._calculate_control_signals(mask, [])
        assert debug["decel_zone"]["state"] == expected
        assert risk is (expected == "AVOID")
    _, _, risk, debug = pilot._calculate_control_signals(mask, [{
        "color": "RED", "center_x": mask.shape[1] - 1, "center_y": (y1 + y2) // 2,
        "bbox": (90, (y1 + y2) // 2, 5, 5), "area": 100,
    }])
    assert risk and debug["targets"][0]["h_dist"] > pilot.profile.beacon_avoid_h_dist_thresh
    assert debug["signals"]["beacon_out_of_range"]
    assert debug["targets"][0]["steer_force"] == 0
    pilot.emergency_cfg = {**saved_emergency, "beacon_out_reverse_enabled": False}
    _, _, risk, _ = pilot._calculate_control_signals(mask, [{
        "color": "RED", "center_x": mask.shape[1] - 1, "center_y": (y1 + y2) // 2,
        "bbox": (90, (y1 + y2) // 2, 5, 5), "area": 100,
    }])
    assert not risk
    pilot.emergency_cfg = reverse_on
    _, _, risk, debug = pilot._calculate_control_signals(mask, [{
        "color": "RED", "center_x": mask.shape[1] // 2, "center_y": int(mask.shape[0] * pilot.emergency_cfg["beacon_bottom_limit"]) + 1,
        "bbox": (45, 75, 5, 5), "area": 100,
    }])
    assert risk and debug["targets"][0]["bottom_obstacle"]
    pilot.emergency_cfg = {**saved_emergency, "beacon_bottom_reverse_enabled": False}
    _, _, risk, _ = pilot._calculate_control_signals(mask, [{
        "color": "RED", "center_x": mask.shape[1] // 2, "center_y": int(mask.shape[0] * pilot.emergency_cfg["beacon_bottom_limit"]) + 1,
        "bbox": (45, 75, 5, 5), "area": 100,
    }])
    assert not risk
    pilot.emergency_cfg = reverse_on
    avoid_mask = np.zeros((100, 100), dtype=np.uint8)
    roi = avoid_mask[y1:y2, :]
    roi.flat[: int(roi.size * ((p.decel_avoid_thresh + 1.0) / 2.0))] = 255
    pilot.emergency_cfg = {**saved_emergency, "decel_reverse_enabled": False}
    _, _, risk, debug = pilot._calculate_control_signals(avoid_mask, [])
    assert debug["decel_zone"]["state"] == "AVOID" and not risk
    pilot.emergency_cfg = saved_emergency
    payload = pilot._overlay_payload(pilot._preview_frame({"road_mask": mask}, debug, 1.0))
    for key in ("beacon_zone", "bottom_obstacle", "far_mask", "near_mask", "border_mask"):
        assert key in payload["regions"]
    wide_hsv = np.zeros((100, 100, 3), dtype=np.uint8)
    wide_hsv[30:40, 10:60] = (60, 255, 255)
    assert not pilot._find_beacons(wide_hsv)
    print("self_check=ok")


def main() -> int:
    import signal

    if __package__:
        from .session import SessionRecorder, replay_session
    else:
        from session import SessionRecorder, replay_session

    parser = argparse.ArgumentParser()
    parser.add_argument("--camera-state", type=Path, default=DEFAULT_CAMERA_STATE)
    parser.add_argument("--mode", default="cw", choices=["cw", "ccw"])
    parser.add_argument("--telemetry-host", default="0.0.0.0")
    parser.add_argument("--telemetry-port", type=int, default=DEFAULT_TELEMETRY_PORT)
    parser.add_argument("--bev-rtsp", default=DEFAULT_BEV_RTSP)
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--self-check", action="store_true")
    operation.add_argument("--record", type=Path, help="record the live run into a new directory")
    operation.add_argument("--replay", type=Path, help="recompute a recorded run offline")
    args = parser.parse_args()

    if args.self_check:
        self_check()
        return 0

    profile = PROFILE_CCW if args.mode == "ccw" else PROFILE_CW
    if args.replay is not None:
        try:
            result = replay_session(args.replay, Autopilot(args.camera_state, profile))
        except (OSError, ValueError, KeyError, cv2.error) as exc:
            parser.error(str(exc))
        print(json.dumps(result, ensure_ascii=False))
        return 0 if result["ok"] else 1

    telemetry = TelemetryWS(args.telemetry_host, args.telemetry_port)
    pilot = Autopilot(args.camera_state, profile, telemetry, BevStreamer(args.bev_rtsp))
    recorder = None
    record_directory = args.record or os.environ.get("A733_RECORD_DIR")
    if record_directory:
        try:
            recorder = SessionRecorder(Path(record_directory), pilot.config, pilot.profile_name)
        except OSError as exc:
            parser.error(str(exc))
        pilot.on_frame = recorder.record_frame
        pilot.on_event = recorder.record_event

    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        telemetry.start()
        print(f"Telemetry WS: ws://{args.telemetry_host}:{args.telemetry_port}/ws")
        pilot.run()
    except KeyboardInterrupt:
        pass
    finally:
        if recorder is not None:
            print(json.dumps(recorder.close(), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
