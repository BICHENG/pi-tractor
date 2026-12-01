#!/usr/bin/env bash
set -euo pipefail

camera_device="${1:-/dev/video0}"
camera_size="${2:-640x480}"
camera_fps="${3:-30}"
mediamtx_bin="/usr/local/bin/mediamtx"
aw_omx_dir="/root/.cache/a733-omx"
aw_omx_sources=(
  "https://raw.githubusercontent.com/orangepi-xunlong/rk-rootfs-build/sun60iw2_packages/bullseye"
  "https://raw.githubusercontent.com/radxa/allwinner-debian/main/packages/arm64"
)

apt_updated=0
apt_install() {
  if [ "$apt_updated" -eq 0 ]; then
    apt-get update
    apt_updated=1
  fi
  DEBIAN_FRONTEND=noninteractive apt-get install -y "$@"
}

if ! command -v gst-launch-1.0 >/dev/null 2>&1 ||
   ! gst-inspect-1.0 v4l2src >/dev/null 2>&1 ||
   ! gst-inspect-1.0 h264parse >/dev/null 2>&1; then
  apt_install gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad
fi
if ! gst-inspect-1.0 rtspclientsink >/dev/null 2>&1; then
  apt_install gstreamer1.0-rtsp
fi
if ! command -v v4l2-ctl >/dev/null 2>&1; then
  apt_install v4l-utils
fi
if ! command -v gpioset >/dev/null 2>&1; then
  apt_install gpiod
fi
if ! command -v wget >/dev/null 2>&1; then
  apt_install wget ca-certificates
fi
if ! python3 - <<'PY' >/dev/null 2>&1
import cv2
import numpy
PY
then
  apt_install python3-opencv python3-numpy
fi

install_aw_omx_encoder() {
  if gst-inspect-1.0 omxh264videoenc >/dev/null 2>&1 &&
     gst-inspect-1.0 omxmjpegvideodec >/dev/null 2>&1; then
    return
  fi
  mkdir -p "$aw_omx_dir"
  cd "$aw_omx_dir"
  for rel in \
    "libcedarc/libcedarc-dev_2.0.0_arm64.deb" \
    "gst-omx-generic1.0/gst-omx-listcomponents_1.18.3-1_arm64.deb" \
    "gst-omx-generic1.0/gstreamer1.0-omx-allwinner_1.18.3-1.1_arm64.deb" \
    "gst-omx-generic1.0/gstreamer1.0-omx-allwinner-config_1.18.3-1.1_arm64.deb"; do
    deb="${rel##*/}"
    if [ ! -s "$deb" ]; then
      rm -f "$deb"
      for cache in /root/.cache/radxa-a733-omx /root/.cache/a733-omx-cache; do
        if [ -s "$cache/$deb" ]; then
          cp "$cache/$deb" "$deb"
          break
        fi
      done
    fi
    if [ ! -s "$deb" ]; then
      for base in "${aw_omx_sources[@]}"; do
        tmp="$deb.tmp"
        rm -f "$tmp"
        if wget -q --timeout=20 --tries=2 "$base/$rel" -O "$tmp"; then
          mv "$tmp" "$deb"
          break
        fi
        rm -f "$tmp"
      done
    fi
    if [ ! -s "$deb" ]; then
      echo "failed to download $deb" >&2
      exit 1
    fi
  done
  apt_install ./*.deb
  ldconfig
  rm -rf /root/.cache/gstreamer-1.0 /var/cache/gstreamer-1.0/registry.* 2>/dev/null || true
}

quiet_cedarc_logs() {
  if [ -f /etc/cedarc.conf ]; then
    sed -i \
      -e 's/^\(cdc_log_level[[:space:]]*=[[:space:]]*\).*/\16/' \
      -e 's/^\(vdec_log_level[[:space:]]*=[[:space:]]*\).*/\16/' \
      -e 's/^\(venc_log_level[[:space:]]*=[[:space:]]*\).*/\16/' \
      /etc/cedarc.conf
  fi
}

install_file() {
  local mode=$1
  local src=$2
  local dst=$3
  local tmp="${dst}.tmp.$$"
  install -m "$mode" "$src" "$tmp"
  mv "$tmp" "$dst"
}

install_aw_omx_encoder
for element in omxh264videoenc omxmjpegvideodec; do
  if ! gst-inspect-1.0 "$element" >/dev/null 2>&1; then
    echo "missing Allwinner GStreamer element $element" >&2
    exit 1
  fi
done
quiet_cedarc_logs

if [[ ! "$camera_device" =~ ^/dev/[A-Za-z0-9_.:/-]+$ ]]; then
  echo "bad camera device: $camera_device" >&2
  exit 1
fi
if [[ ! "$camera_size" =~ ^[0-9]+x[0-9]+$ ]]; then
  echo "bad camera size: $camera_size" >&2
  exit 1
fi
if [[ ! "$camera_fps" =~ ^[1-9][0-9]*$ ]]; then
  echo "bad camera fps: $camera_fps" >&2
  exit 1
fi

if [ ! -x "$mediamtx_bin" ]; then
  echo "missing executable mediamtx at $mediamtx_bin" >&2
  exit 1
fi

install_file 0755 /root/a733_camera_stream.sh /usr/local/bin/a733-camera-stream
install_file 0755 /root/a733_bev_stream.sh /usr/local/bin/a733-bev-stream
install_file 0644 /root/systemd/mediamtx.yml /etc/mediamtx.yml
install_file 0644 /root/systemd/mediamtx.service /etc/systemd/system/mediamtx.service
install_file 0644 /root/systemd/a733-cvpilot.service /etc/systemd/system/a733-cvpilot.service
camera_controls="$(sed -n 's/^CAMERA_CONTROLS=//p' /etc/a733-camera.env 2>/dev/null | tail -1 || true)"
camera_env_tmp="/etc/a733-camera.env.tmp.$$"
cat >"$camera_env_tmp" <<EOF
CAMERA_DEVICE=$camera_device
CAMERA_SIZE=$camera_size
CAMERA_FPS=$camera_fps
CAMERA_STATE_DIR=/run/a733-camera
EOF
if [ -n "$camera_controls" ]; then
  printf 'CAMERA_CONTROLS=%s\n' "$camera_controls" >>"$camera_env_tmp"
fi
mv "$camera_env_tmp" /etc/a733-camera.env

if [ "${A733_IMAGE_BUILD:-0}" = 1 ]; then
  exit 0
fi

systemctl daemon-reload
systemctl enable mediamtx.service
systemctl enable a733-cvpilot.service
systemctl restart mediamtx.service
if systemctl is-active --quiet mediamtx.service; then
  echo "mediamtx.service=active"
else
  echo "mediamtx.service=$(systemctl is-active mediamtx.service 2>/dev/null || true)" >&2
  systemctl --no-pager --full status mediamtx.service >&2 || true
  exit 1
fi
systemctl restart a733-cvpilot.service
if systemctl is-active --quiet a733-cvpilot.service; then
  echo "a733-cvpilot.service=active"
else
  echo "a733-cvpilot.service=$(systemctl is-active a733-cvpilot.service 2>/dev/null || true)" >&2
  systemctl --no-pager --full status a733-cvpilot.service >&2 || true
  exit 1
fi
for _ in $(seq 1 30); do
  if timeout 8s gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/camera protocols=tcp \
      timeout=3000000 ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! \
      fakesink num-buffers=1 sync=false >/dev/null 2>&1; then
    echo "camera=active"
    echo "rtsp=ok"
    timeout 8s gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/bev protocols=tcp \
      timeout=3000000 ! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! \
      fakesink num-buffers=1 sync=false >/dev/null 2>&1 && echo "bev_rtsp=ok" || true
    exit 0
  fi
  sleep 1
done
echo "camera=inactive" >&2
journalctl -u mediamtx -n 80 --no-pager >&2 || true
exit 1
