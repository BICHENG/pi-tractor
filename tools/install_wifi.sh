#!/usr/bin/env bash
set -euo pipefail

sources=${1:-/root}
units=${2:-"$sources/systemd"}
install_dir=/usr/local/lib/a733-wifi
image_build=${A733_IMAGE_BUILD:-0}

if [ "$image_build" != 1 ]; then
  if ! command -v netplan >/dev/null || ! systemctl is-active --quiet systemd-networkd; then
    echo "Wi-Fi setup requires Netplan and systemd-networkd." >&2
    exit 2
  fi
  if ! command -v hostapd >/dev/null || ! command -v dnsmasq >/dev/null ||
     ! command -v nft >/dev/null || ! command -v iw >/dev/null ||
     ! python3 -c 'import yaml' 2>/dev/null; then
    apt-get update
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends hostapd dnsmasq-base nftables iw python3-yaml
  fi
fi

install -d "$install_dir" /etc/udev/rules.d
install -m 0644 "$sources/a733_network.py" "$sources/a733_wifi_ap.py" "$sources/network.html" "$install_dir/"
install -m 0644 "$units/a733-wifi.service" "$units/a733-wifi-ap@.service" /etc/systemd/system/
install -m 0644 "$units/82-a733-wifi-ap.rules" /etc/udev/rules.d/
if [ "$image_build" = 1 ]; then
  exit 0
fi

systemctl daemon-reload
systemctl enable a733-wifi.service
systemctl restart a733-wifi.service
udevadm control --reload-rules
for _ in $(seq 1 50); do
  if [ -S /run/a733-wifi/http.sock ]; then
    echo "a733-wifi.service=active"
    exit 0
  fi
  sleep 0.1
done
systemctl --no-pager --full status a733-wifi.service >&2 || true
exit 1
