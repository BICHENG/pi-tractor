#!/usr/bin/env python3
import base64
import fcntl
import hmac
import json
import os
import re
import shutil
import socketserver
import subprocess
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory

import yaml


INTERFACE = "wlan0"
AP_ADDRESS = "192.168.77.1"
NETPLAN_DIRS = ("lib/netplan", "etc/netplan", "run/netplan")
PROFILE_FILE = Path("etc/netplan/91-pi-tractor-wifi-ui.yaml")
SOCKET_PATH = "/run/a733-wifi/http.sock"
PAGE = Path(__file__).with_name("network.html")
LOCAL_HOST = re.compile(r"(?:127\.0\.0\.1|localhost)(?::[0-9]{1,5})?")


class WifiError(ValueError):
    pass


def command(*args: str) -> str:
    return subprocess.run(
        args, capture_output=True, text=True, encoding="utf-8", errors="replace",
        check=True, timeout=12,
    ).stdout


def wifi_config(root: Path) -> dict:
    result = command("netplan", "get", "--root-dir", str(root), f"wifis.{INTERFACE}")
    data = yaml.load(result, Loader=yaml.BaseLoader)
    return data if isinstance(data, dict) else {}


def credentials(data: object) -> tuple[str, dict]:
    if not isinstance(data, dict):
        raise WifiError("请提交 Wi‑Fi 配置。")
    ssid, password = data.get("ssid"), data.get("password")
    hidden = data.get("hidden", False)
    if not isinstance(ssid, str) or not valid_ssid(ssid):
        raise WifiError("网络名称须为 1–32 个 UTF-8 字节，且不能包含控制字符。")
    if not isinstance(password, str) or not isinstance(hidden, bool):
        raise WifiError("请检查密码和隐藏网络选项。")
    access_point = {}
    if password:
        passphrase = 8 <= len(password) <= 63 and all(32 <= ord(c) <= 126 for c in password)
        if not passphrase and not re.fullmatch(r"[0-9a-fA-F]{64}", password):
            raise WifiError("Wi‑Fi 密码须为 8–63 个可打印 ASCII 字符，或 64 位十六进制密钥。")
        access_point["password"] = password
    if hidden:
        access_point["hidden"] = True
    return ssid, access_point


def valid_ssid(ssid: str) -> bool:
    try:
        return 1 <= len(ssid.encode("utf-8")) <= 32 and all(ord(c) >= 32 and ord(c) != 127 for c in ssid)
    except UnicodeEncodeError:
        return False


def validate_netplan(root: Path, new_config: bytes) -> None:
    with TemporaryDirectory() as temporary:
        staged = Path(temporary)
        for name in NETPLAN_DIRS:
            directory = staged / name
            directory.mkdir(parents=True)
            for source in (root / name).glob("*.yaml"):
                if source.is_file():
                    target = directory / source.name
                    shutil.copyfile(source, target)
                    target.chmod(0o600)
        candidate = staged / PROFILE_FILE
        candidate.write_bytes(new_config)
        candidate.chmod(0o600)
        command("netplan", "generate", "--root-dir", str(staged))


def save_network(root: Path, ssid: str, access_point: dict) -> None:
    path = root / PROFILE_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    with (path.parent / ".a733-wifi.lock").open("ab") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        write_profile(root, path, ssid, access_point)


def write_profile(root: Path, path: Path, ssid: str, access_point: dict) -> None:
    if path.is_symlink():
        raise WifiError("Wi‑Fi 保存文件由系统管理，请先检查板端 Netplan 配置。")
    previous = path.read_bytes() if path.exists() else None
    current_wifi = wifi_config(root)
    config = yaml.safe_load(previous) if previous is not None else None
    if config is None:
        wifi = {} if current_wifi else {"renderer": "networkd", "dhcp4": True, "optional": True}
        config = {"network": {"version": 2, "wifis": {INTERFACE: wifi}}}
    wifi = config["network"]["wifis"][INTERFACE]
    access_points = wifi.setdefault("access-points", {})
    if ssid in current_wifi.get("access-points", {}) and ssid not in access_points:
        raise WifiError("该网络由现有 Netplan 文件管理。要保留原配置，请选择其他网络。")
    access_points[ssid] = access_point
    candidate = yaml.safe_dump(config, allow_unicode=True, sort_keys=False).encode("utf-8")
    if candidate == previous:
        return
    try:
        validate_netplan(root, candidate)
    except (OSError, subprocess.SubprocessError):
        raise WifiError("Netplan 未通过验证。请检查网络名称、密码和板端配置。") from None

    with NamedTemporaryFile(dir=path.parent, prefix=".pi-tractor-wifi-", delete=False) as staged:
        temporary = Path(staged.name)
        try:
            staged.write(candidate)
            staged.flush()
            os.fsync(staged.fileno())
            current = path.read_bytes() if path.exists() else None
            if current != previous or path.is_symlink():
                raise WifiError("配置刚刚发生变化，请刷新页面后重试。")
            os.replace(temporary, path)
            directory = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            temporary.unlink(missing_ok=True)


def iw_ssid(value: str) -> str:
    raw = re.sub(rb"\\x([0-9a-fA-F]{2})", lambda part: bytes([int(part[1], 16)]), value.encode("utf-8"))
    return raw.decode("utf-8", errors="replace")


def iw_fields(output: str) -> dict[str, str]:
    return dict(line.lstrip().split(": ", 1) for line in output.splitlines() if ": " in line)


def status(root: Path) -> dict:
    saved = sorted(wifi_config(root).get("access-points", {}))
    try:
        link = command("iw", "dev", INTERFACE, "link")
        connected = link.startswith("Connected to ")
        ssid = iw_ssid(iw_fields(link).get("SSID", "")) if connected else ""
    except (OSError, subprocess.SubprocessError):
        connected, ssid = None, ""
    try:
        devices = json.loads(command("ip", "-j", "-4", "addr", "show", "dev", INTERFACE))
        addresses = [address["local"] for device in devices for address in device.get("addr_info", [])]
    except (OSError, subprocess.SubprocessError, ValueError):
        addresses = []
    return {"connected": connected, "ssid": ssid, "addresses": addresses, "saved": saved}


def nearby() -> list[dict]:
    try:
        command("ip", "link", "set", "dev", INTERFACE, "up")
        scan = command("iw", "dev", INTERFACE, "scan")
    except (OSError, subprocess.SubprocessError):
        raise WifiError("当前无法扫描。可以手动输入网络名称。") from None
    networks = {}
    for block in re.split(r"^BSS ", scan, flags=re.MULTILINE)[1:]:
        fields = iw_fields(block)
        ssid = iw_ssid(fields.get("SSID", ""))
        signal = re.match(r"-?[0-9]+", fields.get("signal", ""))
        if valid_ssid(ssid) and signal:
            dbm = int(signal[0])
            networks[ssid] = max(dbm, networks.get(ssid, dbm))
    ordered = sorted(networks.items(), key=lambda item: (-item[1], item[0]))
    return [{"ssid": ssid, "signal": signal} for ssid, signal in ordered[:64]]


class WifiHandler(BaseHTTPRequestHandler):
    timeout = 5

    def log_message(self, *_: object) -> None:
        pass

    def reply(self, code: int, result: object) -> None:
        if isinstance(result, bytes):
            content_type, body = "text/html", result
        else:
            content_type, body = "application/json", json.dumps(result, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", f"{content_type}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if code == 401:
            self.send_header("WWW-Authenticate", 'Basic realm="Pi Tractor Wi-Fi"')
        self.send_header(
            "Content-Security-Policy",
            "default-src 'none'; connect-src 'self'; script-src 'unsafe-inline'; "
            "style-src 'unsafe-inline'; form-action 'none'; base-uri 'none'; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(body)

    def allow_access(self) -> bool:
        hosts = self.headers.get_all("Host", [])
        ap_key = getattr(self.server, "ap_key", None)
        if ap_key is None:
            if len(hosts) == 1 and LOCAL_HOST.fullmatch(hosts[0]):
                return True
            self.reply(403, {"error": "请通过本机 SSH 转发访问。"})
            return False
        if hosts not in ([AP_ADDRESS], [f"{AP_ADDRESS}:80"]):
            self.reply(403, {"error": f"请通过 http://{AP_ADDRESS}/ 打开管理页。"})
            return False
        credentials = self.headers.get_all("Authorization", [])
        expected = b"Basic " + base64.b64encode(f"setup:{ap_key}".encode("ascii"))
        if len(credentials) != 1 or not hmac.compare_digest(credentials[0].encode("utf-8"), expected):
            self.reply(401, {"error": "请使用 setup 和板子的 AP 密码登录。"})
            return False
        return True

    def do_GET(self) -> None:
        if not self.allow_access():
            return
        try:
            if self.path == "/":
                self.reply(200, PAGE.read_bytes())
            elif self.path == "/status":
                self.reply(200, status(self.server.netplan_root))
            else:
                self.reply(404, {"error": "页面不存在。"})
        except (OSError, subprocess.SubprocessError, yaml.YAMLError):
            self.reply(500, {"error": "读取失败。请检查板端网络服务。"})

    def do_POST(self) -> None:
        if not self.allow_access():
            return
        if self.headers.get_all("Origin", []) != [f"http://{self.headers['Host']}"]:
            self.reply(403, {"error": "请从本机管理页面提交。"})
            return
        lengths = self.headers.get_all("Content-Length", [])
        if (
            len(lengths) != 1 or not re.fullmatch(r"[0-9]{1,4}", lengths[0])
            or not 0 < int(lengths[0]) <= 1024 or self.headers.get("Transfer-Encoding") is not None
            or self.headers.get_content_type() != "application/json"
        ):
            self.reply(400, {"error": "请求格式无效。"})
            return
        try:
            request = json.loads(self.rfile.read(int(lengths[0])))
            if self.path == "/scan":
                self.reply(200, {"networks": nearby()})
            elif self.path == "/profiles":
                ssid, access_point = credentials(request)
                save_network(self.server.netplan_root, ssid, access_point)
                self.reply(200, {"ssid": ssid})
            else:
                self.reply(404, {"error": "页面不存在。"})
        except WifiError as error:
            self.reply(422, {"error": str(error)})
        except (UnicodeError, json.JSONDecodeError):
            self.reply(400, {"error": "请求格式无效。"})
        except (OSError, subprocess.SubprocessError, yaml.YAMLError, KeyError, TypeError):
            self.reply(500, {"error": "操作失败。请检查板端 Netplan 配置。"})


def main() -> None:
    with socketserver.UnixStreamServer(SOCKET_PATH, WifiHandler) as server:
        server.netplan_root = Path("/")
        os.chmod(SOCKET_PATH, 0o600)
        server.serve_forever()


if __name__ == "__main__":
    main()
