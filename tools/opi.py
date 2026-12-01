#!/usr/bin/env python3
import argparse
import base64
import hashlib
import importlib.util
import json
import os
import shlex
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from types import ModuleType


def load_board_config() -> ModuleType | None:
    path = Path(__file__).resolve().parent.parent / "board_ip.py"
    if not path.exists():
        return None
    spec = importlib.util.spec_from_file_location("board_ip", path)
    if spec is None or spec.loader is None:
        return None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class BoardArgumentParser(argparse.ArgumentParser):
    visible_commands: list[str] = []

    def error(self, message: str) -> None:
        if message.startswith("argument command: invalid choice:") and self.visible_commands:
            command = message.split(":", 2)[-1].split("(", 1)[0].strip()
            common = ", ".join(self.visible_commands)
            message = f"argument command: invalid choice: {command} (run --help; common commands: {common})"
        super().error(message)


ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = ROOT.parent
BOARD_CONFIG = load_board_config()
DEPLOY_HOSTS = [str(ip).strip() for ip in getattr(BOARD_CONFIG, "BOARDS", []) if str(ip).strip()]
HOST = os.environ.get("OPI_HOST", DEPLOY_HOSTS[0] if DEPLOY_HOSTS else "").strip()
USER = os.environ.get("OPI_USER", "root")
PASSWORD = os.environ.get("OPI_PASSWORD")
KEY_PATH = os.environ.get("OPI_KEY", getattr(BOARD_CONFIG, "SSH_KEY", ""))
KEY = Path(KEY_PATH).expanduser() if KEY_PATH else None
REMOTE = f"{USER}@{HOST}"
REMOTE_HOME = "~" if USER == "root" else f"/home/{USER}"
REMOTE_HOME_PATH = "/root" if USER == "root" else f"/home/{USER}"
SCRIPTS = [
    "opi_probe.sh",
    "encoder_watch.py",
    "a733_resources.sh",
    "a733_quad_sim.c",
    "a733_counter.py",
    "a733_chassis_ws.py",
    "irq_bench.py",
    "a733_camera_stream.sh",
    "a733_bev_stream.sh",
    "a733_ros_adapter.sh",
    "install_camera.sh",
    "install_chassis_service.sh",
]
MEDIAMTX_VERSION = "v1.19.2"
MEDIAMTX_ARCHIVE = f"mediamtx_{MEDIAMTX_VERSION}_linux_arm64.tar.gz"
MEDIAMTX_URL = f"https://github.com/bluenviron/mediamtx/releases/download/{MEDIAMTX_VERSION}/{MEDIAMTX_ARCHIVE}"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
CAMERA_STATUS_SHELL = (
    "printf 'mediamtx=%s\\n' \"$(systemctl is-active mediamtx 2>/dev/null || true)\"; "
    "printf 'cvpilot=%s\\n' \"$(systemctl is-active a733-cvpilot 2>/dev/null || true)\"; "
    "if pgrep -af '[a]733-camera-stream|[g]st-launch-1.0.*rtspclientsink.*camera' >/dev/null; "
    "then echo camera=active; else echo camera=inactive; fi; "
    "if curl -fsS --max-time 3 http://127.0.0.1:8889/camera/ >/dev/null; "
    "then echo webrtc_page=ok; else echo webrtc_page=fail; fi; "
    "if curl -fsS --max-time 3 http://127.0.0.1:8889/bev/ >/dev/null; "
    "then echo bev_page=ok; else echo bev_page=fail; fi; "
    "if timeout 8s gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/camera protocols=tcp "
    "timeout=3000000 ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! "
    "fakesink num-buffers=1 sync=false >/dev/null 2>&1; then echo codec_name=h264; echo rtsp=ok; else echo rtsp=fail; fi; "
    "if timeout 8s gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/bev protocols=tcp "
    "timeout=3000000 ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! "
    "fakesink num-buffers=1 sync=false >/dev/null 2>&1; then echo bev_rtsp=ok; else echo bev_rtsp=fail; fi; "
    "if [ -s /run/a733-camera/state.json ]; then "
    "printf 'camera_state=%s\\n' \"$(cat /run/a733-camera/state.json)\"; "
    "latest=$(ls -t /run/a733-camera/frame-*.yv12 2>/dev/null | head -1); "
    "if [ -n \"$latest\" ]; then "
    "printf 'camera_frame=%s bytes=%s\\n' \"$latest\" \"$(stat -c %s \"$latest\")\"; "
    "else echo camera_frame=missing; fi; "
    "else echo camera_state=missing; fi; "
    "[ -s /run/a733-bev/state.json ] && printf 'bev_state=%s\\n' \"$(cat /run/a733-bev/state.json)\" || echo bev_state=missing; "
    "[ -e /dev/shm/a733-bev-frame ] && printf 'bev_shm=%s bytes=%s\\n' /dev/shm/a733-bev-frame \"$(stat -c %s /dev/shm/a733-bev-frame)\" || echo bev_shm=missing; "
    "journalctl -u mediamtx -n 12 --no-pager 2>/dev/null | "
    "grep -E 'path camera|path bev|stream is available|is reading|ERR|WAR' || true"
)
CVPILOT_FILES = [
    "bev_segmentation.py",
    "processor.py",
    "session.py",
    "run.sh",
]
CVPILOT_CONFIG = "cvpilot_config.json"
CAMERA_ROOT_FILES = {"a733_camera_stream.sh", "a733_bev_stream.sh", "install_camera.sh"}
CHASSIS_ROOT_FILES = {
    "a733_chassis_ws.py",
    "install_chassis_service.sh",
}
CAMERA_SYSTEMD_FILES = {"a733-camera.env", "a733-cvpilot.service", "mediamtx.yml", "mediamtx.service"}
CHASSIS_SYSTEMD_FILES = {"a733-chassis.service", "a733-chassis-ws.service"}
ROS_SYSTEMD_FILES = {"a733-ros-adapter.service"}
WIFI_FILES = ("a733_network.py", "network.html")
CHASSIS_WIRING = {
    "pwm.steering": {"pin", "channel"},
    "pwm.motor": {"forward_pin", "reverse_pin", "forward_channel", "reverse_channel"},
    "encoder": {"a_pin", "b_pin", "power_pin", "a_line", "b_line", "power_line"},
    "aux": {"button_pin", "button_line", "sensor_pin", "sensor_line"},
}
INSTALLED_SERVICE_FILES = {
    "camera": (
        "/etc/mediamtx.yml",
        "/etc/systemd/system/mediamtx.service",
        "/etc/systemd/system/a733-cvpilot.service",
        "/usr/local/bin/a733-camera-stream",
        "/usr/local/bin/a733-bev-stream",
    ),
    "chassis": (
        "/etc/systemd/system/a733-chassis.service",
        "/etc/systemd/system/a733-chassis-ws.service",
        "/root/src/chassisd/chassisd",
    ),
    "wifi": ("/etc/systemd/system/a733-wifi.service",),
}
CHASSISD_FILES = [
    "Makefile",
    "main.cpp",
    "config.cpp",
    "config.h",
    "chassisd.cpp",
    "chassisd.h",
]
SYSTEMD_FILES = [
    "a733-camera.env",
    "a733-cvpilot.service",
    "a733-chassis.service",
    "a733-chassis-ws.service",
    "a733-ros-adapter.service",
    "a733-wifi.service",
    "mediamtx.yml",
    "mediamtx.service",
]
WEBUI_FILES = [
    "index.html",
]
def run(args: list[str], *, display: str | None = None) -> None:
    print("+", display or " ".join(args), flush=True)
    subprocess.run(args, check=True)


def run_input(args: list[str], data: bytes, *, display: str | None = None) -> None:
    print("+", display or " ".join(args), flush=True)
    subprocess.run(args, input=data, check=True)


def ssh_args() -> list[str]:
    args = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new", "-o", "ConnectTimeout=8"]
    if KEY is not None and KEY.is_file():
        args += ["-i", str(KEY)]
    return args


def scp_args() -> list[str]:
    return ["scp", *ssh_args()[1:]]


def local_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def remote_abs(path: str) -> str:
    if path == "~":
        return REMOTE_HOME_PATH
    if path.startswith("~/"):
        return REMOTE_HOME_PATH + path[1:]
    return path


def remote_exec(command: str, *, display: str | None = None, data: bytes | None = None) -> None:
    if not PASSWORD:
        args = [*ssh_args(), REMOTE, command]
        if data is None:
            run(args, display=display)
        else:
            run_input(args, data, display=display)
        return

    import paramiko

    print("+", display or f"ssh {REMOTE} {command}", flush=True)
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
        stdin, stdout, stderr = client.exec_command(command)
        if data is not None:
            stdin.write(data.decode("utf-8"))
            stdin.channel.shutdown_write()
        out = stdout.read().decode("utf-8", errors="replace")
        err = stderr.read().decode("utf-8", errors="replace")
        status = stdout.channel.recv_exit_status()
    finally:
        client.close()
    if out:
        print(out, end="")
    if err:
        print(err, end="", file=sys.stderr)
    if status:
        raise subprocess.CalledProcessError(status, display or command)


def remote_exec_text(command: str, *, display: str | None = None, quiet: bool = False) -> str:
    if not PASSWORD:
        args = [*ssh_args(), REMOTE, command]
        if not quiet:
            print("+", display or " ".join(args), flush=True)
        completed = subprocess.run(args, check=False, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if completed.stdout and not quiet:
            print(completed.stdout, end="")
        if completed.stderr and not quiet:
            print(completed.stderr, end="", file=sys.stderr)
        if completed.returncode:
            raise subprocess.CalledProcessError(completed.returncode, display or " ".join(args))
        return completed.stdout

    import paramiko

    if not quiet:
        print("+", display or f"ssh {REMOTE} {command}", flush=True)
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
        _, stdout, stderr = client.exec_command(command)
        out = stdout.read().decode("utf-8", errors="replace")
        err = stderr.read().decode("utf-8", errors="replace")
        status = stdout.channel.recv_exit_status()
    finally:
        client.close()
    if out and not quiet:
        print(out, end="")
    if err and not quiet:
        print(err, end="", file=sys.stderr)
    if status:
        raise subprocess.CalledProcessError(status, display or command)
    return out


def remote_hashes(remote_dir: str, names: list[str]) -> dict[str, str]:
    remote_dir = remote_abs(remote_dir)
    if not names:
        return {}
    command = f"cd {shlex.quote(remote_dir)} 2>/dev/null && sha256sum " + " ".join(shlex.quote(name) for name in names) + " 2>/dev/null || true"
    hashes: dict[str, str] = {}
    for line in remote_exec_text(command, quiet=True).splitlines():
        parts = line.split(maxsplit=1)
        if len(parts) == 2:
            hashes[Path(parts[1]).name] = parts[0]
    return hashes


def upload_files(paths: list[Path], remote_dir: str) -> list[Path]:
    remote_dir = remote_abs(remote_dir)
    remote = remote_hashes(remote_dir, [path.name for path in paths])
    changed = [path for path in paths if remote.get(path.name) != local_sha256(path)]
    if not changed:
        print(f"= {REMOTE}:{remote_dir} up to date ({len(paths)} files)", flush=True)
        return []
    if not PASSWORD:
        run([*scp_args(), *(str(path) for path in changed), f"{REMOTE}:{remote_dir}/"])
        return changed

    import paramiko

    print("+", f"sftp {len(changed)} files {REMOTE}:{remote_dir}/", flush=True)
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
        sftp = client.open_sftp()
        try:
            for path in changed:
                sftp.put(str(path), f"{remote_dir}/{path.name}")
        finally:
            sftp.close()
    finally:
        client.close()
    return changed


def remote_file_hash(remote_path: str) -> str:
    remote_path = remote_abs(remote_path)
    return remote_exec_text(f"[ -f {shlex.quote(remote_path)} ] && sha256sum {shlex.quote(remote_path)} | cut -d' ' -f1 || true", quiet=True).strip()


def remote_file_info(remote_path: str) -> tuple[str, int] | None:
    remote_path = remote_abs(remote_path)
    out = remote_exec_text(
        f"[ -f {shlex.quote(remote_path)} ] && sha256sum {shlex.quote(remote_path)} && stat -c %Y {shlex.quote(remote_path)} || true",
        quiet=True,
    ).splitlines()
    if len(out) < 2:
        return None
    return out[0].split()[0], int(out[1])


def upload_bytes(data: bytes, remote_path: str, *, display: str | None = None, compare_path: str | None = None) -> bool:
    remote_path = remote_abs(remote_path)
    remote = remote_file_hash(compare_path or remote_path)
    if remote == hashlib.sha256(data).hexdigest():
        print(f"= {REMOTE}:{remote_abs(compare_path or remote_path)} up to date", flush=True)
        return False
    tmp_path = f"{remote_path}.{os.getpid()}.tmp"
    if not PASSWORD:
        run_input([*ssh_args(), REMOTE, f"cat > {shlex.quote(tmp_path)} && mv {shlex.quote(tmp_path)} {shlex.quote(remote_path)}"], data, display=display)
        return True

    import paramiko

    print("+", display or f"sftp bytes {REMOTE}:{remote_path}", flush=True)
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
        sftp = client.open_sftp()
        try:
            with sftp.file(tmp_path, "wb") as remote_file:
                remote_file.write(data)
        finally:
            sftp.close()
    finally:
        client.close()
    remote_exec(f"mv {shlex.quote(tmp_path)} {shlex.quote(remote_path)}")
    return True


def download_file(remote_path: str, local_path: Path) -> None:
    remote_path = remote_abs(remote_path)
    print("+", f"download {REMOTE}:{remote_path} {local_path}", flush=True)
    if not PASSWORD:
        run([*scp_args(), f"{REMOTE}:{remote_path}", str(local_path)])
        return

    import paramiko

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
        sftp = client.open_sftp()
        try:
            sftp.get(remote_path, str(local_path))
        finally:
            sftp.close()
    finally:
        client.close()


def merge_json_template(template, values):
    if isinstance(template, dict) and isinstance(values, dict):
        merged = {}
        for key, template_value in template.items():
            merged[key] = template_value if key == "_ui" else merge_json_template(template_value, values.get(key, template_value))
        for key, value in values.items():
            if key not in merged and key != "_ui":
                merged[key] = value
        return merged
    return values


def sync_json_config(local_path: Path, remote_path: str) -> bool:
    remote_info = remote_file_info(remote_path)
    if remote_info is None:
        return upload_bytes(local_path.read_bytes(), remote_path, display=f"upload {REMOTE}:{remote_abs(remote_path)}")
    remote_hash, remote_mtime = remote_info
    local_hash = local_sha256(local_path)
    if remote_hash == local_hash:
        print(f"= {REMOTE}:{remote_abs(remote_path)} up to date", flush=True)
        return False
    if remote_mtime > int(local_path.stat().st_mtime):
        remote_data = json.loads(remote_exec_text(f"cat {shlex.quote(remote_abs(remote_path))}", quiet=True))
        remote_data.pop("processor", None)
        merged = merge_json_template(json.loads(local_path.read_text(encoding="utf-8")), remote_data)
        local_path.write_text(json.dumps(merged, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"= merged board values into {local_path}", flush=True)
    return upload_bytes(local_path.read_bytes(), remote_path, display=f"upload {REMOTE}:{remote_abs(remote_path)}")


def ini_values(text: str) -> dict[tuple[str, str], str]:
    values: dict[tuple[str, str], str] = {}
    section = ""
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].split(";", 1)[0].strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1].strip()
            continue
        if "=" in line and section:
            key, value = (part.strip() for part in line.split("=", 1))
            values[(section, key)] = value
    return values


def merge_ini_values(template: str, board_values: dict[tuple[str, str], str]) -> str:
    section = ""
    lines: list[str] = []
    for raw in template.splitlines():
        text = raw.strip()
        if text.startswith("[") and text.endswith("]"):
            section = text[1:-1].strip()
        if "=" in text and section:
            key = text.split("=", 1)[0].strip()
            if key not in CHASSIS_WIRING.get(section, ()):
                value = board_values.get((section, key))
                if value is not None:
                    raw = f"{key} = {value}"
        lines.append(raw)
    return "\n".join(lines) + ("\n" if template.endswith("\n") else "")


def sync_chassis_ini() -> bool:
    local_path = PROJECT_ROOT / "config" / "chassis.ini"
    remote_path = f"{REMOTE_HOME_PATH}/config/chassis.ini"
    remote_info = remote_file_info(remote_path)
    if remote_info is None:
        print(f"+ upload config {REMOTE}:{remote_path} (missing on board)", flush=True)
        return upload_bytes(local_path.read_bytes(), remote_path, display=f"upload config {REMOTE}:{remote_path}")
    remote_abs_path = remote_abs(remote_path)
    merged = merge_ini_values(local_path.read_text(encoding="utf-8"), ini_values(remote_exec_text(f"cat {shlex.quote(remote_abs_path)}", quiet=True)))
    if merged != local_path.read_text(encoding="utf-8"):
        local_path.write_text(merged, encoding="utf-8")
        print("= merged board chassis.ini values into local config/chassis.ini", flush=True)
    return upload_bytes(merged.encode("utf-8"), remote_path, display=f"upload config {REMOTE}:{remote_path}")


def self_check() -> None:
    template = "[a]\nkeep = local\nnew = local\n\n[b]\nonly_local = 1\n"
    merged = merge_ini_values(template, ini_values("[a]\nkeep = board\nold = board\n"))
    assert "keep = board" in merged
    assert "new = local" in merged
    assert "old = board" not in merged
    chassis = (PROJECT_ROOT / "config" / "chassis.ini").read_text(encoding="utf-8")
    board = ini_values(chassis)
    original = board.copy()
    for section, keys in CHASSIS_WIRING.items():
        for key in keys:
            board[section, key] = "999"
    board["drive.pid", "kp"] = "0.23"
    original["drive.pid", "kp"] = "0.23"
    assert ini_values(merge_ini_values(chassis, board)) == original
    merged_json = merge_json_template({"_ui": {"a.b": {"type": "number"}}, "a": {"b": 1, "c": 2}}, {"_ui": {}, "a": {"b": 9}})
    assert merged_json["_ui"] == {"a.b": {"type": "number"}}
    assert merged_json["a"] == {"b": 9, "c": 2}
    print("self_check=ok")


def sync(_: argparse.Namespace) -> set[str]:
    changed_services: set[str] = set()

    def mark(files: list[Path], service: str) -> None:
        if files:
            changed_services.add(service)

    remote_exec("mkdir -p ~/config")
    root_files = upload_files(
        [ROOT / name for name in (*SCRIPTS, *WIFI_FILES)], REMOTE_HOME if not PASSWORD else REMOTE_HOME_PATH
    )
    if any(path.name in CAMERA_ROOT_FILES for path in root_files):
        changed_services.add("camera")
    if any(path.name in CHASSIS_ROOT_FILES for path in root_files):
        changed_services.add("chassis")
    if any(path.name == "a733_ros_adapter.sh" for path in root_files):
        changed_services.add("ros")
    if any(path.name in WIFI_FILES for path in root_files):
        changed_services.add("wifi")
    remote_exec("sed -i 's/\\r$//' " + " ".join(f"~/{s}" for s in SCRIPTS))
    remote_exec("chmod +x " + " ".join(f"~/{s}" for s in SCRIPTS))
    remote_exec("mkdir -p ~/webui")
    mark(upload_files(
        [PROJECT_ROOT / "webui" / name for name in WEBUI_FILES],
        f"{REMOTE_HOME}/webui" if not PASSWORD else f"{REMOTE_HOME_PATH}/webui",
    ), "chassis")
    remote_exec("mkdir -p ~/src/a733_chassis_counter")
    mark(upload_files(
        [
            PROJECT_ROOT / "kernel" / "a733_chassis_counter" / "Makefile",
            PROJECT_ROOT / "kernel" / "a733_chassis_counter" / "a733_chassis_counter.c",
        ],
        f"{REMOTE_HOME}/src/a733_chassis_counter" if not PASSWORD else f"{REMOTE_HOME_PATH}/src/a733_chassis_counter",
    ), "chassis")
    remote_exec("mkdir -p ~/src/a733_chassis_pwm")
    mark(upload_files(
        [
            PROJECT_ROOT / "kernel" / "a733_chassis_pwm" / "Makefile",
            PROJECT_ROOT / "kernel" / "a733_chassis_pwm" / "a733_chassis_pwm.c",
        ],
        f"{REMOTE_HOME}/src/a733_chassis_pwm" if not PASSWORD else f"{REMOTE_HOME_PATH}/src/a733_chassis_pwm",
    ), "chassis")
    remote_exec("mkdir -p ~/src/chassisd")
    mark(upload_files(
        [PROJECT_ROOT / "chassisd" / name for name in CHASSISD_FILES],
        f"{REMOTE_HOME}/src/chassisd" if not PASSWORD else f"{REMOTE_HOME_PATH}/src/chassisd",
    ), "chassis")
    remote_home = REMOTE_HOME if not PASSWORD else REMOTE_HOME_PATH
    mark(upload_files([PROJECT_ROOT / "ros2" / "a733_chassis" / "a733_chassis_node.py"], remote_home), "ros")
    remote_exec("mkdir -p ~/systemd")
    systemd_files = upload_files(
        [PROJECT_ROOT / "systemd" / name for name in SYSTEMD_FILES],
        f"{REMOTE_HOME}/systemd" if not PASSWORD else f"{REMOTE_HOME_PATH}/systemd",
    )
    if any(path.name in CAMERA_SYSTEMD_FILES for path in systemd_files):
        changed_services.add("camera")
    if any(path.name in CHASSIS_SYSTEMD_FILES for path in systemd_files):
        changed_services.add("chassis")
    if any(path.name in ROS_SYSTEMD_FILES for path in systemd_files):
        changed_services.add("ros")
    if any(path.name == "a733-wifi.service" for path in systemd_files):
        changed_services.add("wifi")
    if sync_cvpilot():
        print("= cvpilot files updated", flush=True)
        changed_services.add("camera")
    if sync_chassis_ini():
        changed_services.add("chassis")
    return changed_services


def sync_cvpilot() -> list[Path]:
    remote_exec("mkdir -p ~/cvpilot")
    remote_dir = f"{REMOTE_HOME}/cvpilot" if not PASSWORD else f"{REMOTE_HOME_PATH}/cvpilot"
    changed = upload_files([PROJECT_ROOT / "cvpilot" / name for name in CVPILOT_FILES], remote_dir)
    if sync_json_config(PROJECT_ROOT / "cvpilot" / CVPILOT_CONFIG, f"{remote_dir}/{CVPILOT_CONFIG}"):
        changed.append(PROJECT_ROOT / "cvpilot" / CVPILOT_CONFIG)
    remote_exec("chmod +x ~/cvpilot/run.sh")
    return changed


def missing_installed_services() -> set[str]:
    checks = []
    for service, paths in INSTALLED_SERVICE_FILES.items():
        tests = " && ".join(f"test -s {shlex.quote(path)}" for path in paths)
        if service == "wifi":
            tests += " && systemctl is-active --quiet a733-wifi.service"
        checks.append(f"{tests} || echo {shlex.quote(service)}")
    missing = set(remote_exec_text("; ".join(checks), quiet=True).split())
    for service in sorted(missing):
        print(f"= {service} install missing; install required", flush=True)
    return missing


def ssh(script: str, *, sudo_password: str | None = None, args: list[str] | None = None) -> None:
    parts = []
    if sudo_password:
        parts.append(f"OPI_SUDO_PASSWORD={shlex.quote(sudo_password)}")
    parts.extend([f"~/{script}", *(shlex.quote(arg) for arg in args or [])])
    remote_cmd = " ".join(parts)
    display = " ".join(["OPI_SUDO_PASSWORD=***", *parts[1:]]) if sudo_password else None
    remote_exec(remote_cmd, display=display)


def raw_ssh(command: str, *, sudo_password: str | None = None) -> None:
    if sudo_password:
        quoted = shlex.quote(command)
        command = f"printf '%s\\n' {shlex.quote(sudo_password)} | sudo -S -p '' bash -lc {quoted}"
        display = f"printf '%s\\n' *** | sudo -S -p '' bash -lc {quoted}"
    else:
        display = command
    remote_exec(command, display=display)


def raw_ssh_text(command: str, *, sudo_password: str | None = None, display: str | None = None) -> str:
    if sudo_password:
        quoted = shlex.quote(command)
        command = f"printf '%s\\n' {shlex.quote(sudo_password)} | sudo -S -p '' bash -lc {quoted}"
        display = display or f"printf '%s\\n' *** | sudo -S -p '' bash -lc {quoted}"
    else:
        display = display or command
    return remote_exec_text(command, display=display)


def remote(args: argparse.Namespace) -> None:
    data = Path(args.file).read_bytes() if args.file else sys.stdin.buffer.read()
    data = data.replace(b"\xef\xbb\xbf", b"").replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    remote_exec("bash -s", data=data, display="ssh ... bash -s")


def ws_frame(payload: dict[str, object]) -> bytes:
    data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    mask = os.urandom(4)
    if len(data) < 126:
        header = bytes([0x81, 0x80 | len(data)])
    elif len(data) < 65536:
        header = bytes([0x81, 0x80 | 126]) + len(data).to_bytes(2, "big")
    else:
        header = bytes([0x81, 0x80 | 127]) + len(data).to_bytes(8, "big")
    return header + mask + bytes(byte ^ mask[index % 4] for index, byte in enumerate(data))


def ws_recv(sock: socket.socket) -> dict[str, object]:
    header = sock.recv(2)
    if len(header) < 2:
        raise RuntimeError("short websocket frame")
    length = header[1] & 0x7F
    if length == 126:
        length = int.from_bytes(sock.recv(2), "big")
    elif length == 127:
        length = int.from_bytes(sock.recv(8), "big")
    data = bytearray()
    while len(data) < length:
        data.extend(sock.recv(length - len(data)))
    return json.loads(data.decode("utf-8"))


def ws_exchange(sock: socket.socket, payload: dict[str, object]) -> dict[str, object]:
    reply = ws_request(sock, payload)
    print(json.dumps({"request": payload, "reply": reply}, separators=(",", ":")))
    return reply


def ws_request(sock: socket.socket, payload: dict[str, object]) -> dict[str, object]:
    sock.sendall(ws_frame(payload))
    return ws_recv(sock)


def chassis_ws_connect(port: int = 8766) -> socket.socket:
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    sock = socket.create_connection((HOST, port), timeout=3)
    sock.sendall((
        "GET /ws HTTP/1.1\r\n"
        f"Host: {HOST}:{port}\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n"
    ).encode("ascii"))
    header = b""
    while b"\r\n\r\n" not in header:
        header += sock.recv(4096)
    expected = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
    if expected.encode("ascii") not in header:
        sock.close()
        raise RuntimeError("bad websocket accept")
    return sock


def probe(args: argparse.Namespace) -> None:
    sync(args)
    ssh("opi_probe.sh")


def table(args: argparse.Namespace) -> None:
    sync(args)
    ssh("opi_probe.sh", args=["--table"])


def resources(args: argparse.Namespace) -> None:
    sync(args)
    ssh("a733_resources.sh")


def encoder_watch(args: argparse.Namespace) -> None:
    sync(args)
    ssh(
        "encoder_watch.py",
        args=[
            "--chip",
            args.chip,
            "--a-line",
            str(args.a_line),
            "--b-line",
            str(args.b_line),
            "--seconds",
            str(args.seconds),
            "--bias",
            args.bias,
            "--pulses-per-rev",
            str(args.pulses_per_rev),
        ],
    )


def build_ros_args(args: argparse.Namespace) -> list[str]:
    ros_args = []
    for name, value in (("hz", args.hz),):
        if value is not None:
            ros_args.extend(["-p", f"{name}:={value}"])
    return ros_args


def run_chassis_node(args: argparse.Namespace, *, do_sync: bool) -> None:
    if args.seconds < 0:
        raise ValueError("--seconds must be >= 0")

    if do_sync:
        sync(args)

    ros_args = build_ros_args(args)
    node_cmd = '"$HOME/a733_ros_adapter.sh"'
    if ros_args:
        node_cmd += " --ros-args " + " ".join(shlex.quote(arg) for arg in ros_args)

    if args.seconds:
        node_cmd = (
            f"timeout --signal=INT {args.seconds:g} {node_cmd}; "
            'status=$?; [ "$status" -eq 0 ] || [ "$status" -eq 124 ]'
        )

    raw_ssh("bash -lc " + shlex.quote(node_cmd))


def chassis_node(args: argparse.Namespace) -> None:
    run_chassis_node(args, do_sync=True)


def camera_probe(args: argparse.Namespace) -> None:
    command = r'''
set -u
echo "== camera devices =="
ls -l /dev/video* /dev/media* 2>/dev/null || true
if command -v v4l2-ctl >/dev/null 2>&1; then
  v4l2-ctl --list-devices 2>/dev/null || true
  for node in /dev/video*; do
    [ -e "$node" ] || continue
    echo "-- $node --"
    v4l2-ctl -d "$node" --list-formats-ext 2>/dev/null | sed -n '1,120p'
  done
else
  echo "v4l2-ctl missing"
fi
echo "== stream tools =="
command -v ffmpeg >/dev/null 2>&1 && ffmpeg -version | head -1 || echo "ffmpeg missing"
command -v gst-launch-1.0 >/dev/null 2>&1 && gst-launch-1.0 --version | head -1 || echo "gstreamer missing"
if command -v gst-inspect-1.0 >/dev/null 2>&1; then
  echo "== gstreamer h264 encoders =="
  for encoder in omxh264videoenc v4l2h264enc v4l2slh264enc openh264enc; do
    gst-inspect-1.0 "$encoder" >/dev/null 2>&1 && echo "present $encoder" || true
  done
  echo "== gstreamer v4l2codecs =="
  gst-inspect-1.0 v4l2codecs 2>/dev/null | sed -n '1,80p' || true
fi
echo "== ffmpeg hardware h264 encoders =="
command -v ffmpeg >/dev/null 2>&1 && ffmpeg -hide_banner -encoders 2>/dev/null | grep -Ei 'h264_(v4l2m2m|omx|vaapi)' || true
command -v mediamtx >/dev/null 2>&1 && mediamtx --version 2>&1 | head -1 || echo "mediamtx missing"
'''
    raw_ssh("bash -lc " + shlex.quote(command))


def camera_status(args: argparse.Namespace) -> None:
    raw_ssh("bash -lc " + shlex.quote(CAMERA_STATUS_SHELL))


def run_camera_install(args: argparse.Namespace) -> None:
    cache_dir = PROJECT_ROOT / ".cache"
    cache_dir.mkdir(exist_ok=True)
    archive = cache_dir / MEDIAMTX_ARCHIVE
    if not archive.exists():
        print("+", f"download {MEDIAMTX_URL}", flush=True)
        urllib.request.urlretrieve(MEDIAMTX_URL, archive)
    remote_exec("mkdir -p ~/.cache")
    upload_files([archive], f"{REMOTE_HOME}/.cache" if not PASSWORD else f"{REMOTE_HOME_PATH}/.cache")
    command = rf'''
set -euo pipefail
if ! command -v mediamtx >/dev/null 2>&1; then
  tmp=$(mktemp -d /root/.cache/a733-mediamtx.XXXXXX)
  cd "$tmp"
  tar -xzf /root/.cache/{shlex.quote(MEDIAMTX_ARCHIVE)} mediamtx
  install -m 0755 mediamtx /usr/local/bin/mediamtx
  cd /
  rm -rf "$tmp"
fi
/root/install_camera.sh {shlex.quote(args.device)} {shlex.quote(args.size)} {int(args.fps)}
'''
    raw_ssh("bash -lc " + shlex.quote(command))


def uninstall_cvpilot(_: argparse.Namespace) -> None:
    command = r'''
set -euo pipefail
systemctl disable --now a733-cvpilot.service 2>/dev/null || true
pkill -f '^bash /usr/local/bin/[a]733-bev-stream' 2>/dev/null || true
rm -f /etc/systemd/system/a733-cvpilot.service /usr/local/bin/a733-bev-stream
rm -rf /root/cvpilot /run/a733-bev /dev/shm/a733-bev-frame
systemctl daemon-reload
echo "a733-cvpilot=uninstalled"
'''
    raw_ssh("bash -lc " + shlex.quote(command))


def run_chassis_install(_: argparse.Namespace) -> None:
    raw_ssh("bash -lc /root/install_chassis_service.sh")


def run_ros_install(_: argparse.Namespace) -> None:
    command = r'''
set -euo pipefail
/root/a733_ros_adapter.sh --check
mkdir -p /root/.ros/log
tmp=/etc/systemd/system/a733-ros-adapter.service.tmp.$$
install -m 0644 /root/systemd/a733-ros-adapter.service "$tmp"
mv "$tmp" /etc/systemd/system/a733-ros-adapter.service
systemctl daemon-reload
systemctl enable a733-ros-adapter.service
if systemctl restart a733-ros-adapter.service && systemctl is-active --quiet a733-ros-adapter.service; then
  echo "a733-ros-adapter.service=active"
else
  echo "a733-ros-adapter.service=$(systemctl is-active a733-ros-adapter.service 2>/dev/null || true)" >&2
  systemctl --no-pager --full status a733-ros-adapter.service >&2 || true
  exit 1
fi
'''
    raw_ssh("bash -lc " + shlex.quote(command))


def run_wifi_install(args: argparse.Namespace) -> None:
    unsupported = 1 if getattr(args, "install_wifi", False) else 0
    command = rf'''
set -euo pipefail
if ! command -v netplan >/dev/null || ! systemctl is-active --quiet systemd-networkd; then
  echo "Wi-Fi setup requires Netplan and systemd-networkd." >&2
  exit {unsupported}
fi
if ! python3 -c 'import yaml' 2>/dev/null; then
  apt-get update
  DEBIAN_FRONTEND=noninteractive apt-get install -y python3-yaml
fi
tmp=/etc/systemd/system/a733-wifi.service.tmp.$$
install -m 0644 /root/systemd/a733-wifi.service "$tmp"
mv "$tmp" /etc/systemd/system/a733-wifi.service
systemctl daemon-reload
systemctl enable a733-wifi.service
systemctl restart a733-wifi.service
for _ in $(seq 1 50); do
  if [ -S /run/a733-wifi/http.sock ]; then
    echo "a733-wifi.service=active"
    exit 0
  fi
  sleep 0.1
done
systemctl --no-pager --full status a733-wifi.service >&2 || true
exit 1
'''
    raw_ssh("bash -lc " + shlex.quote(command))


def require_install_flags(args: argparse.Namespace) -> None:
    missing = [name for name in ("install_camera", "install_chassis", "install_ros") if not hasattr(args, name)]
    if missing:
        flags = ", ".join("--" + name.replace("_", "-") for name in missing)
        raise SystemExit(f"missing deploy option(s): {flags}")


def install_deploy(args: argparse.Namespace, service: str, command: str) -> None:
    print(f"! {command} == deploy --install-{service}; deploy is the normal entry.", flush=True)
    args.install_camera = service == "camera"
    args.install_chassis = service == "chassis"
    args.install_ros = service == "ros"
    deploy(args)


def deploy(args: argparse.Namespace) -> None:
    if DEPLOY_HOSTS:
        for host in DEPLOY_HOSTS:
            set_host(host)
            print(f"== deploy {REMOTE} ==", flush=True)
            deploy_one(args)
        return
    deploy_one(args)


def deploy_one(args: argparse.Namespace) -> None:
    require_install_flags(args)
    if getattr(args, "uninstall_cvpilot", False):
        uninstall_cvpilot(args)
        return
    requested = {
        service for service, selected in (
            ("camera", args.install_camera),
            ("chassis", args.install_chassis),
            ("ros", args.install_ros),
            ("wifi", getattr(args, "install_wifi", False)),
        ) if selected
    }
    changed = sync(args)
    if requested:
        changed = requested
    else:
        changed |= missing_installed_services()
        if "ros" in changed:
            ros_ready = remote_exec_text(
                "/root/a733_ros_adapter.sh --check >/dev/null 2>&1 && echo ready || true",
                quiet=True,
            ).strip() == "ready"
            if not ros_ready:
                changed.remove("ros")
    if not changed:
        print("= services unchanged; install skipped", flush=True)
        return
    if "wifi" in changed:
        run_wifi_install(args)
    if "camera" in changed:
        run_camera_install(args)
    else:
        print("= camera deploy skipped", flush=True)
    if "chassis" in changed:
        run_chassis_install(args)
    else:
        print("= chassis deploy skipped", flush=True)
    if "ros" in changed:
        run_ros_install(args)
    else:
        print("= ros deploy skipped", flush=True)


def set_host(host: str) -> None:
    global HOST, REMOTE
    HOST = host
    REMOTE = f"{USER}@{HOST}"


def install_camera(args: argparse.Namespace) -> None:
    install_deploy(args, "camera", "install-camera")


def install_chassis_service(args: argparse.Namespace) -> None:
    install_deploy(args, "chassis", "install-chassis-service")


def install_ros_adapter_service(args: argparse.Namespace) -> None:
    install_deploy(args, "ros", "install-ros-adapter-service")


def chassisd_self_check(args: argparse.Namespace) -> None:
    raw_ssh("bash -lc 'cd ~/src/chassisd && make && ./chassisd --config ~/config/chassis.ini --self-check'")


def chassisd_request(args: argparse.Namespace, request: str) -> None:
    command = r'''
set -euo pipefail
sock=/run/a733-chassis.sock
if [ ! -S "$sock" ]; then
  echo "missing $sock; run deploy" >&2
  exit 1
fi
export CHASSISD_SOCK="$sock"
python3 - <<'PY'
import os
import socket

with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
    client.connect(os.environ["CHASSISD_SOCK"])
    client.sendall(__REQUEST__)
    print(client.recv(4096).decode().strip())
PY
'''
    command = command.replace("__REQUEST__", repr((request + "\n").encode("ascii")))
    raw_ssh("bash -lc " + shlex.quote(command))


def chassisd_raw_command(args: argparse.Namespace) -> None:
    command = list(args.command)
    if command and command[0] == "--":
        command = command[1:]
    request = " ".join(command).strip()
    if not request:
        raise ValueError("missing chassisd command")
    chassisd_request(args, request)


def chassisd_state(args: argparse.Namespace) -> None:
    chassisd_request(args, "state")


def chassisd_reload_config(args: argparse.Namespace) -> None:
    chassisd_request(args, "reload_config")


def chassisd_stop(args: argparse.Namespace) -> None:
    chassisd_request(args, "stop")


def chassisd_beep(args: argparse.Namespace) -> None:
    chassisd_request(args, f"beep {args.ms} {args.pwm}")


def chassisd_steering_center(args: argparse.Namespace) -> None:
    chassisd_request(args, "steering 0")


def chassisd_zero_odom(args: argparse.Namespace) -> None:
    chassisd_request(args, "zero_odom")


def chassis_ws_self_check(args: argparse.Namespace) -> None:
    raw_ssh("python3 ~/a733_chassis_ws.py --self-check")


def chassis_ws_state(args: argparse.Namespace) -> None:
    with chassis_ws_connect() as client:
        reply = ws_exchange(client, {})
    if reply.get("status") != "ok" or "count" not in reply:
        raise SystemExit("bad websocket state reply")


def pull_board(args: argparse.Namespace) -> None:
    out_dir = PROJECT_ROOT / ".cache" / "board-pull"
    out_dir.mkdir(exist_ok=True)
    files = (
        ("/root/a733_counter.py", "a733_counter.py"),
        ("/root/a733_chassis_ws.py", "a733_chassis_ws.py"),
        ("/root/a733_chassis_node.py", "a733_chassis_node.py"),
        ("/root/webui/index.html", "webui/index.html"),
        ("/root/config/chassis.ini", "config/chassis.ini"),
        ("/root/src/chassisd/main.cpp", "chassisd/main.cpp"),
        ("/root/src/chassisd/config.cpp", "chassisd/config.cpp"),
        ("/root/src/chassisd/config.h", "chassisd/config.h"),
        ("/root/src/chassisd/chassisd.cpp", "chassisd/chassisd.cpp"),
        ("/root/src/chassisd/chassisd.h", "chassisd/chassisd.h"),
        ("/root/src/a733_chassis_counter/a733_chassis_counter.c", "kernel/a733_chassis_counter/a733_chassis_counter.c"),
        ("/root/src/a733_chassis_pwm/a733_chassis_pwm.c", "kernel/a733_chassis_pwm/a733_chassis_pwm.c"),
        ("/usr/local/bin/a733-camera-stream", "tools/a733_camera_stream.sh"),
        ("/usr/local/bin/a733-bev-stream", "tools/a733_bev_stream.sh"),
        ("/etc/mediamtx.yml", "systemd/mediamtx.yml"),
        ("/etc/systemd/system/mediamtx.service", "systemd/mediamtx.service"),
        ("/etc/systemd/system/a733-cvpilot.service", "systemd/a733-cvpilot.service"),
        ("/etc/modprobe.d/a733-chassis.conf", "systemd/modprobe.d/a733-chassis.conf"),
        ("/etc/modules-load.d/a733-chassis.conf", "systemd/modules-load.d/a733-chassis.conf"),
        ("/etc/a733-camera.env", "systemd/a733-camera.env"),
        ("/etc/systemd/system/a733-chassis.service", "systemd/a733-chassis.service"),
        ("/etc/systemd/system/a733-chassis-ws.service", "systemd/a733-chassis-ws.service"),
        ("/etc/systemd/system/a733-ros-adapter.service", "systemd/a733-ros-adapter.service"),
    )
    for item in files:
        remote_path, relative_path, *flags = item
        optional = bool(flags and flags[0])
        local_path = out_dir / relative_path
        local_path.parent.mkdir(parents=True, exist_ok=True)
        if PASSWORD:
            import paramiko

            client = paramiko.SSHClient()
            client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            try:
                client.connect(HOST, username=USER, password=PASSWORD, look_for_keys=False, allow_agent=False, timeout=15)
                sftp = client.open_sftp()
                try:
                    try:
                        sftp.get(remote_path, str(local_path))
                    except FileNotFoundError:
                        if optional:
                            print(f"{local_path} skipped")
                            continue
                        raise
                finally:
                    sftp.close()
            finally:
                client.close()
        else:
            if optional:
                probe = subprocess.run(
                    [*ssh_args(), REMOTE, f"test -f {shlex.quote(remote_path)}"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
                if probe.returncode:
                    print(f"{local_path} skipped")
                    continue
            run([*scp_args(), f"{REMOTE}:{remote_path}", str(local_path)])
        print(local_path)


def irq_bench(args: argparse.Namespace) -> None:
    sync(args)
    bench_args = [
        "--chip",
        args.chip,
        "--a-line",
        str(args.a_line),
        "--b-line",
        str(args.b_line),
        "--cycles",
        str(args.cycles),
        "--delay-us",
        args.delay_us,
        "--repeat",
        str(args.repeat),
    ]
    if args.reverse:
        bench_args.append("--reverse")
    if args.summary:
        bench_args.append("--summary")
    if args.busy_wait:
        bench_args.append("--busy-wait")
    ssh("irq_bench.py", args=bench_args)


def main() -> None:
    parser = BoardArgumentParser(description="Deploy and operate the A733 board.")
    parser.add_argument("--sudo-password", default=os.environ.get("OPI_SUDO_PASSWORD"))
    sub = parser.add_subparsers(required=True, metavar="command")

    def add_camera_install_parser(name: str, **kwargs: object) -> None:
        camera_install = sub.add_parser(name, **kwargs)
        camera_install.add_argument("--device", default="/dev/video0")
        camera_install.add_argument("--size", default="640x480")
        camera_install.add_argument("--fps", type=int, default=30)
        camera_install.set_defaults(func=install_camera)

    sub.add_parser("sync").set_defaults(func=sync)
    sub.add_parser("push-board").set_defaults(func=sync)
    sub.add_parser("camera-probe", help="show USB camera formats on the board").set_defaults(func=camera_probe)
    sub.add_parser("camera-status", help="check MediaMTX, WebRTC, RTSP and frame files").set_defaults(func=camera_status)
    add_camera_install_parser("install-camera", help="install or reconfigure camera streaming")
    deploy_parser = sub.add_parser("deploy", help="sync files and install changed board services")
    deploy_parser.add_argument("--device", default="/dev/video0")
    deploy_parser.add_argument("--size", default="640x480")
    deploy_parser.add_argument("--fps", type=int, default=30)
    deploy_parser.add_argument("--install-camera", action="store_true")
    deploy_parser.add_argument("--install-chassis", action="store_true")
    deploy_parser.add_argument("--install-ros", action="store_true")
    deploy_parser.add_argument("--install-wifi", action="store_true", help="install the Wi-Fi page for SSH forwarding")
    deploy_parser.add_argument("--uninstall-cvpilot", action="store_true")
    deploy_parser.set_defaults(func=deploy)
    sub.add_parser("install-chassis-service", help="install or refresh chassis services").set_defaults(func=install_chassis_service, device="/dev/video0", size="640x480", fps=30)
    sub.add_parser("install-ros-adapter-service").set_defaults(func=install_ros_adapter_service, device="/dev/video0", size="640x480", fps=30)
    sub.add_parser("chassisd-self-check").set_defaults(func=chassisd_self_check)
    chassisd_raw_command_parser = sub.add_parser("chassisd-raw-command")
    chassisd_raw_command_parser.add_argument("command", nargs=argparse.REMAINDER)
    chassisd_raw_command_parser.set_defaults(func=chassisd_raw_command)
    sub.add_parser("chassisd-state", help="print chassis service state").set_defaults(func=chassisd_state)
    sub.add_parser("chassisd-reload-config", help="reload /root/config/chassis.ini in chassisd").set_defaults(func=chassisd_reload_config)
    sub.add_parser("chassisd-stop", help="stop motor output").set_defaults(func=chassisd_stop)
    chassisd_beep_parser = sub.add_parser("chassisd-beep", help="run low PWM Beep")
    chassisd_beep_parser.add_argument("ms", type=int)
    chassisd_beep_parser.add_argument("pwm", type=int, nargs="?", default=1)
    chassisd_beep_parser.set_defaults(func=chassisd_beep)
    sub.add_parser("chassisd-steering-center").set_defaults(func=chassisd_steering_center)
    sub.add_parser("chassisd-zero-odom", help="set odometry zero to the current encoder count").set_defaults(func=chassisd_zero_odom)
    sub.add_parser("chassis-ws-self-check").set_defaults(func=chassis_ws_self_check)
    sub.add_parser("chassis-ws-state", help="check the WebUI WebSocket service").set_defaults(func=chassis_ws_state)
    sub.add_parser("pull-board").set_defaults(func=pull_board)
    remote_parser = sub.add_parser("remote", help="run a bash snippet on the board")
    remote_parser.add_argument("file", nargs="?")
    remote_parser.set_defaults(func=remote)
    sub.add_parser("probe").set_defaults(func=probe)
    sub.add_parser("table").set_defaults(func=table)
    sub.add_parser("resources").set_defaults(func=resources)

    encoder = sub.add_parser("encoder-watch")
    encoder.add_argument("--chip", default="gpiochip0")
    encoder.add_argument("--a-line", type=int, default=140)
    encoder.add_argument("--b-line", type=int, default=141)
    encoder.add_argument("--seconds", type=float, default=30)
    encoder.add_argument("--bias", choices=["as-is", "disable", "pull-down", "pull-up"], default="as-is")
    encoder.add_argument("--pulses-per-rev", type=float, default=12)
    encoder.set_defaults(func=encoder_watch)

    chassis_node_parser = sub.add_parser("chassis-node")
    chassis_node_parser.add_argument("--seconds", type=float, default=0)
    chassis_node_parser.add_argument("--hz", type=float)
    chassis_node_parser.set_defaults(func=chassis_node)

    bench = sub.add_parser("irq-bench")
    bench.add_argument("--chip", default="/dev/gpiochip0")
    bench.add_argument("--a-line", type=int, default=99)
    bench.add_argument("--b-line", type=int, default=100)
    bench.add_argument("--cycles", type=int, default=1000)
    bench.add_argument("--delay-us", default="1000,500,200,100,50")
    bench.add_argument("--repeat", type=int, default=1)
    bench.add_argument("--summary", action="store_true")
    bench.add_argument("--busy-wait", action="store_true")
    bench.add_argument("--reverse", action="store_true")
    bench.set_defaults(func=irq_bench)

    visible_commands = [
        "deploy",
        "chassisd-stop",
        "chassisd-state",
        "chassis-ws-state",
        "camera-status",
        "camera-probe",
        "remote",
        "chassisd-zero-odom",
    ]
    actions_by_dest = {action.dest: action for action in sub._choices_actions}
    sub._choices_actions[:] = [actions_by_dest[name] for name in visible_commands]
    parser.visible_commands = visible_commands

    args = parser.parse_args()
    if not HOST:
        parser.error("set OPI_HOST or add a board to board_ip.py (see board_ip.example.py)")
    args.func(args)

if __name__ == "__main__":
    main()
