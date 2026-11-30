#!/usr/bin/env python3
import argparse
import base64
import contextlib
import hashlib
import io
import json
import os
import socket
import threading
import time
from itertools import count
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent


WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MOCK_MODES = ("lane", "beacon")


def ws_recv(conn: socket.socket) -> str | None:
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
    mask = conn.recv(4) if header[1] & 0x80 else b""
    data = bytearray()
    while len(data) < length:
        chunk = conn.recv(length - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    if mask:
        for index, byte in enumerate(data):
            data[index] = byte ^ mask[index % 4]
    return data.decode("utf-8", "replace")


def ws_send(conn: socket.socket, payload: dict[str, object]) -> None:
    data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    if len(data) < 126:
        header = bytes([0x81, len(data)])
    elif len(data) < 65536:
        header = bytes([0x81, 126]) + len(data).to_bytes(2, "big")
    else:
        header = bytes([0x81, 127]) + len(data).to_bytes(8, "big")
    conn.sendall(header + data)


def sim_reply(state: dict[str, object], data: dict[str, object]) -> dict[str, object]:
    if "control_claim" in data:
        state.update(control_owner=1, control_locked=1)
    if data.get("stop"):
        state.update(target_encoder_rate=0, measured_encoder_rate=0, motor_pwm=0, steering=0.0)
    if "steering" in data:
        state["steering"] = float(data["steering"])
    if "target_encoder_rate" in data:
        state["target_encoder_rate"] = state["measured_encoder_rate"] = float(data["target_encoder_rate"])
        state["motor_pwm"] = int(max(-255, min(255, state["target_encoder_rate"] / 4)))
    if "motor_pwm" in data:
        state["motor_pwm"] = int(max(-255, min(255, int(float(data["motor_pwm"])))))
        state["measured_encoder_rate"] = state["motor_pwm"] * 4
        state["target_encoder_rate"] = 0
    if data.get("zero_odom"):
        state["count"] = 0
    return state


def initial_state() -> dict[str, object]:
    return {
        "status": "ok",
        "control_owner": 0,
        "control_locked": 0,
        "target_encoder_rate": 0,
        "measured_encoder_rate": 0,
        "motor_pwm": 0,
        "steering": 0,
        "count": 0,
        "encoder_power_value": 1,
    }


def http_response(status: int, body: bytes, content_type: str = "text/plain; charset=utf-8") -> bytes:
    reason = {200: "OK", 204: "No Content", 404: "Not Found"}.get(status, "Status")
    return (
        f"HTTP/1.1 {status} {reason}\r\n"
        f"Content-Type: {content_type}\r\n"
        f"Content-Length: {len(body)}\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n"
    ).encode("ascii") + body


def handle_ws(conn: socket.socket, state: dict[str, object], state_lock: threading.Lock) -> None:
    with conn:
        request = conn.recv(4096).decode("utf-8", "replace")
        target = request.splitlines()[0].split()[1] if request.splitlines() else ""
        key = ""
        for line in request.splitlines():
            if line.lower().startswith("sec-websocket-key:"):
                key = line.split(":", 1)[1].strip()
                break
        if not key:
            if target == "/favicon.ico":
                conn.sendall(http_response(204, b""))
                return
            if target in ("/", "/index.html"):
                conn.sendall(http_response(200, (ROOT / "webui" / "index.html").read_bytes(), "text/html; charset=utf-8"))
                return
            conn.sendall(http_response(404, b"not found\n"))
            return
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
        conn.sendall((
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        ).encode("ascii"))
        while True:
            try:
                payload = ws_recv(conn)
            except OSError:
                return
            if payload is None:
                return
            data = json.loads(payload)
            print("control=" + json.dumps(data, separators=(",", ":")), flush=True)
            with state_lock:
                reply = dict(sim_reply(state, data))
            ws_send(conn, reply)


def serve_ws(host: str, port: int) -> tuple[threading.Event, int]:
    stop = threading.Event()
    state = initial_state()
    state_lock = threading.Lock()
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(4)
    server.settimeout(0.2)

    def loop() -> None:
        with server:
            while not stop.is_set():
                try:
                    conn, _ = server.accept()
                except TimeoutError:
                    continue
                threading.Thread(target=handle_ws, args=(conn, state, state_lock), daemon=True).start()

    threading.Thread(target=loop, daemon=True).start()
    return stop, int(server.getsockname()[1])


def write_state(state_dir: Path, width: int, height: int, fps: int) -> Path:
    state_dir.mkdir(parents=True, exist_ok=True)
    state = {
        "device": "cvpilot-sim",
        "width": width,
        "height": height,
        "fps": fps,
        "raw_format": "YV12",
        "frame_bytes": width * height * 3 // 2,
        "latest_pattern": str(state_dir / "frame-%05d.yv12"),
        "rtsp": "",
        "webrtc": "",
        "mjpeg_decoder": "mock",
        "h264_encoder": "",
    }
    path = state_dir / "state.json"
    path.write_text(json.dumps(state, separators=(",", ":")), encoding="utf-8")
    return path


def video_frames(path: Path, width: int, height: int):
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise RuntimeError(f"cannot open video: {path}")
    while True:
        ok, frame = cap.read()
        if not ok:
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            continue
        yield cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)


def mock_frames(width: int, height: int, fps: int, mode: str):
    for index in count():
        frame = np.zeros((height, width, 3), dtype=np.uint8)
        y0 = int(height * 0.58)
        phase = int((index * 4) % max(1, width))
        cv2.line(frame, (width // 3, height - 1), (width // 2 - 30, y0), (255, 255, 255), 18)
        cv2.line(frame, (width * 2 // 3, height - 1), (width // 2 + 30, y0), (255, 255, 255), 18)
        cv2.rectangle(frame, (max(0, phase - 12), int(height * 0.68)), (min(width - 1, phase + 12), int(height * 0.82)), (255, 255, 255), -1)
        if mode == "beacon":
            cv2.rectangle(frame, (int(width * 0.2), int(height * 0.52)), (int(width * 0.28), int(height * 0.68)), (0, 0, 255), -1)
            cv2.rectangle(frame, (int(width * 0.72), int(height * 0.5)), (int(width * 0.8), int(height * 0.66)), (0, 255, 0), -1)
        yield frame


def write_frame(state_dir: Path, index: int, frame) -> None:
    path = state_dir / f"frame-{index:05d}.yv12"
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(cv2.cvtColor(frame, cv2.COLOR_BGR2YUV_YV12).tobytes())
    tmp.replace(path)
    for stale in sorted(state_dir.glob("frame-*.yv12"), key=lambda p: p.stat().st_mtime, reverse=True)[2:]:
        stale.unlink(missing_ok=True)


def self_check() -> None:
    state = initial_state()
    assert sim_reply(state, {"control_claim": 100})["control_owner"] == 1
    state = sim_reply(state, {"target_encoder_rate": 800, "steering": 0.5})
    assert state["target_encoder_rate"] == 800.0 and state["motor_pwm"] == 200 and state["steering"] == 0.5
    state = sim_reply(state, {"motor_pwm": -40})
    assert state["motor_pwm"] == -40 and state["measured_encoder_rate"] == -160
    state = sim_reply(state, {"stop": True})
    assert state["motor_pwm"] == 0 and state["measured_encoder_rate"] == 0 and state["steering"] == 0
    shared = initial_state()
    sim_reply(shared, {"target_encoder_rate": 500})
    assert sim_reply(shared, {})["target_encoder_rate"] == 500.0
    stop, port = serve_ws("127.0.0.1", 0)
    clients: list[socket.socket] = []
    try:
        def connect() -> socket.socket:
            key = base64.b64encode(os.urandom(16)).decode("ascii")
            client = socket.create_connection(("127.0.0.1", port), timeout=1)
            client.settimeout(1)
            client.sendall((
                "GET /ws HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{port}\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode("ascii"))
            header = b""
            while b"\r\n\r\n" not in header:
                header += client.recv(4096)
            clients.append(client)
            return client

        a, b = connect(), connect()
        with contextlib.redirect_stdout(io.StringIO()):
            ws_send(a, {"target_encoder_rate": 500, "steering": 0.25})
            json.loads(ws_recv(a) or "{}")
            ws_send(b, {})
            reply = json.loads(ws_recv(b) or "{}")
        assert reply["target_encoder_rate"] == 500.0 and reply["motor_pwm"] == 125 and reply["steering"] == 0.25
    finally:
        stop.set()
        for client in clients:
            client.close()
    print("self_check=ok")


def main() -> None:
    parser = argparse.ArgumentParser(description="Local cvpilot board-shaped camera and WebSocket simulator.")
    parser.add_argument("--state-dir", type=Path, default=Path(".cache/cvpilot-sim"))
    parser.add_argument("--ws-host", default="127.0.0.1")
    parser.add_argument("--ws-port", type=int, default=8766)
    parser.add_argument("--frames", type=int, default=0, help="0 means run until Ctrl+C")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--mode", choices=MOCK_MODES, default="beacon")
    parser.add_argument("--video-in", type=Path)
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()

    if args.self_check:
        self_check()
        return

    state_dir = args.state_dir.resolve()
    stop_ws, ws_port = serve_ws(args.ws_host, args.ws_port)
    state_path = write_state(state_dir, args.width, args.height, args.fps)
    frames = video_frames(args.video_in, args.width, args.height) if args.video_in else mock_frames(args.width, args.height, args.fps, args.mode)
    print(f"camera_state={state_path}")
    print(f"ws=ws://{args.ws_host}:{ws_port}/ws")
    print(f"webui=http://{args.ws_host}:{ws_port}/")
    print(f"run=python cvpilot/bev_segmentation.py --camera-state {state_path}")
    try:
        next_frame_at = time.perf_counter()
        for index, frame in enumerate(frames):
            if args.frames and index >= args.frames:
                break
            write_frame(state_dir, index, frame)
            next_frame_at += 1.0 / args.fps
            time.sleep(max(0.0, next_frame_at - time.perf_counter()))
    finally:
        stop_ws.set()


if __name__ == "__main__":
    main()
