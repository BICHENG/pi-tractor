#!/usr/bin/env python3
import fcntl
import ipaddress
import json
import os
import re
import secrets
import signal
import socket
import subprocess
import sys
import time
from http.server import HTTPServer
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory

from a733_network import AP_ADDRESS, INTERFACE, WifiHandler, command


SUBNET = ipaddress.ip_network(f"{AP_ADDRESS}/24", strict=False)
STATE = Path("/var/lib/a733-wifi")
TABLE = "a733_wifi_ap"
INTERFACE_NAME = re.compile(r"[A-Za-z0-9_.-]{1,15}")


def usb_interface(device: Path) -> str:
    device = device.resolve(strict=True)
    name = device.name
    if name == INTERFACE or name.startswith("p2p-") or not INTERFACE_NAME.fullmatch(name):
        raise ValueError("the onboard station and P2P interfaces cannot start an AP")
    if not (device / "wireless").exists() and not (device / "phy80211").exists():
        raise ValueError("the device is not a Wi-Fi interface")
    if not any((parent / "subsystem").resolve() == Path("/sys/bus/usb") for parent in device.parents):
        raise ValueError("only a USB Wi-Fi interface can start an AP")
    onboard_radio = Path("/sys/class/net") / INTERFACE / "phy80211"
    if (device / "phy80211").resolve() == onboard_radio.resolve():
        raise ValueError("the USB interface shares the onboard station radio")
    return name


def check_adapter(interface: str) -> None:
    info = command("iw", "dev", interface, "info")
    phy = re.search(r"^\s*wiphy\s+(\d+)\s*$", info, re.MULTILINE)
    if not phy or not re.search(r"^\s*\* AP\s*$", command("iw", "phy", f"phy{phy[1]}", "info"), re.MULTILINE):
        raise ValueError(f"{interface} does not advertise AP mode")

    for link in json.loads(command("ip", "-j", "-4", "addr", "show")):
        for address in link.get("addr_info", []):
            network = ipaddress.ip_network(f"{address['local']}/{address['prefixlen']}", strict=False)
            if network.overlaps(SUBNET):
                raise ValueError(f"the AP subnet {SUBNET} overlaps an existing network")


def device_password() -> str:
    path = STATE / "ap-key"
    try:
        password = path.read_text(encoding="ascii").strip()
    except FileNotFoundError:
        password = secrets.token_urlsafe(18)
        with NamedTemporaryFile(dir=STATE, mode="w", encoding="ascii") as handle:
            handle.write(password + "\n")
            handle.flush()
            os.fsync(handle.fileno())
            os.link(handle.name, path)
    if not re.fullmatch(r"[A-Za-z0-9_-]{24}", password):
        raise ValueError("invalid AP key in the device state directory")
    path.chmod(0o600)
    return password


def hostapd_config(interface: str, ssid: str, password: str, control: Path) -> str:
    return (
        f"interface={interface}\ndriver=nl80211\nssid={ssid}\nctrl_interface={control}\n"
        "hw_mode=g\nchannel=6\nauth_algs=1\n"
        "wpa=2\nwpa_key_mgmt=WPA-PSK\nrsn_pairwise=CCMP\nap_isolate=1\n"
        f"wpa_passphrase={password}\n"
    )


def firewall(interface: str) -> str:
    return f'''
table inet {TABLE} {{
  chain input {{
    type filter hook input priority -50; policy accept;
    iifname "{interface}" ip daddr {{ 255.255.255.255, {AP_ADDRESS} }} udp sport 68 udp dport 67 accept
    iifname "{interface}" ip daddr {AP_ADDRESS} tcp dport 80 accept
    iifname "{interface}" drop
  }}
  chain forward {{
    type filter hook forward priority -50; policy accept;
    iifname "{interface}" drop
    oifname "{interface}" drop
  }}
}}
'''


def quiet(*args: str) -> None:
    try:
        subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4)
    except (OSError, subprocess.TimeoutExpired):
        pass


def stop(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=2)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


class ApServer(HTTPServer):
    timeout = 0.3
    allow_reuse_address = True

    def __init__(self, interface: str, password: str):
        self.interface = interface
        self.ap_key = password
        self.netplan_root = Path("/")
        super().__init__((AP_ADDRESS, 80), WifiHandler)

    def server_bind(self) -> None:
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, self.interface.encode() + b"\0")
        super().server_bind()


def wait_for_ap(process: subprocess.Popen, interface: str, control: Path) -> None:
    for _ in range(50):
        if process.poll() is not None:
            break
        if (control / interface).is_socket():
            try:
                result = command("hostapd_cli", "-p", str(control), "-i", interface, "status")
            except subprocess.CalledProcessError:
                result = ""
            if "state=ENABLED" in result.splitlines():
                return
        time.sleep(0.1)
    raise ValueError(f"hostapd did not start on {interface}")


def announce(ssid: str, password: str) -> None:
    print(f"AP ready: {ssid} at http://{AP_ADDRESS}/", flush=True)
    try:
        fd = os.open("/dev/console", os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
        with os.fdopen(fd, "w", encoding="ascii") as console:
            console.write(f"\nPi Tractor Wi-Fi setup\nSSID: {ssid}\nKey: {password}\n"
                          f"Page: http://{AP_ADDRESS}/ (user setup, same key)\n")
    except OSError:
        print("AP key is available to root in /var/lib/a733-wifi/ap-key", flush=True)


def serve(interface: str, device: Path) -> None:
    check_adapter(interface)
    mac = (device / "address").read_text(encoding="ascii").strip().replace(":", "")
    if not re.fullmatch(r"[0-9a-fA-F]{12}", mac):
        raise ValueError("invalid MAC address on the USB interface")
    ssid = f"PiTractor-Setup-{mac[-6:].upper()}"
    key = device_password()
    children = []
    cidr = f"{AP_ADDRESS}/{SUBNET.prefixlen}"
    try:
        quiet("nft", "delete", "table", "inet", TABLE)
        subprocess.run(("nft", "-f", "-"), input=firewall(interface), text=True, check=True, timeout=10)
        command("ip", "-4", "addr", "add", cidr, "dev", interface)
        command("ip", "link", "set", interface, "up")
        with TemporaryDirectory(prefix="a733-ap-", dir="/run") as temporary:
            config = Path(temporary) / "hostapd.conf"
            control = Path(temporary) / "control"
            config.write_text(hostapd_config(interface, ssid, key, control), encoding="ascii")
            ap = subprocess.Popen(("hostapd", str(config)))
            children.append(ap)
            wait_for_ap(ap, interface, control)
            dhcp = subprocess.Popen((
                "dnsmasq", "--keep-in-foreground", "--conf-file=/dev/null", "--port=0", "--bind-interfaces",
                f"--interface={interface}", "--except-interface=lo", f"--listen-address={AP_ADDRESS}",
                "--dhcp-range=192.168.77.20,192.168.77.100,255.255.255.0,1h",
                "--dhcp-option=3", "--dhcp-option=6", "--leasefile-ro", "--log-facility=-", "--pid-file",
            ))
            children.append(dhcp)
            with ApServer(interface, key) as server:
                announce(ssid, key)
                while device.exists() and ap.poll() is None and dhcp.poll() is None:
                    server.handle_request()
                if device.exists():
                    raise ValueError(f"an AP process stopped on {interface}")
    finally:
        for process in reversed(children):
            stop(process)
        quiet("ip", "-4", "addr", "del", cidr, "dev", interface)
        quiet("nft", "delete", "table", "inet", TABLE)


def terminate(_signal: int, _frame: object) -> None:
    raise SystemExit(0)


def main() -> None:
    os.umask(0o077)
    signal.signal(signal.SIGTERM, terminate)
    device = Path(sys.argv[1])
    try:
        interface = usb_interface(device)
        with (STATE / "ap.lock").open("ab") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                print("Another USB Wi-Fi adapter already provides the management AP", flush=True)
                return
            serve(interface, device)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"Wi-Fi AP failed: {error}", file=sys.stderr)
        raise SystemExit(1) from None


if __name__ == "__main__":
    main()
