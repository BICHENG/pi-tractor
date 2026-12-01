#!/usr/bin/env bash
set -euo pipefail

mode="${1:-run}"
env_file="${A733_CAMERA_ENV:-/etc/a733-camera.env}"
if [ -f "$env_file" ]; then
  # shellcheck disable=SC1090
  . "$env_file"
fi

camera_device="${CAMERA_DEVICE:-/dev/video0}"
camera_size="${CAMERA_SIZE:-640x480}"
camera_fps="${CAMERA_FPS:-30}"
state_dir="${CAMERA_STATE_DIR:-/run/a733-camera}"
camera_controls="${CAMERA_CONTROLS:-}"
preflight_log_dir="$state_dir/preflight"

if [[ ! "$camera_device" =~ ^/dev/[A-Za-z0-9_.:/-]+$ ]]; then
  echo "bad CAMERA_DEVICE=$camera_device" >&2
  exit 1
fi
if [[ ! "$camera_size" =~ ^[0-9]+x[0-9]+$ ]]; then
  echo "bad CAMERA_SIZE=$camera_size" >&2
  exit 1
fi
if [[ ! "$camera_fps" =~ ^[1-9][0-9]*$ ]]; then
  echo "bad CAMERA_FPS=$camera_fps" >&2
  exit 1
fi
if [[ ! "$state_dir" =~ ^/[A-Za-z0-9_.:/-]+$ ]]; then
  echo "bad CAMERA_STATE_DIR=$state_dir" >&2
  exit 1
fi
if [ -n "$camera_controls" ]; then
  if [[ ! "$camera_controls" =~ ^[A-Za-z0-9_]+=-?[0-9]+(,[A-Za-z0-9_]+=-?[0-9]+)*$ ]]; then
    echo "bad CAMERA_CONTROLS=$camera_controls" >&2
    exit 1
  fi
  v4l2-ctl -d "$camera_device" --set-ctrl "$camera_controls"
fi

width="${camera_size%x*}"
height="${camera_size#*x}"
frame_bytes=$((width * height * 3 / 2))
gst_encoder=""

if command -v gst-inspect-1.0 >/dev/null 2>&1; then
  gst-inspect-1.0 omxh264videoenc >/dev/null 2>&1 && gst_encoder="omxh264videoenc"
fi

mkdir -p "$preflight_log_dir"

write_state() {
  mkdir -p "$state_dir"
  cat >"$state_dir/state.json" <<STATE
{"device":"$camera_device","width":$width,"height":$height,"fps":$camera_fps,"raw_format":"YV12","frame_bytes":$frame_bytes,"latest_pattern":"$state_dir/frame-%05d.yv12","rtsp":"rtsp://127.0.0.1:8554/camera","webrtc":"http://127.0.0.1:8889/camera/","mjpeg_decoder":"omxmjpegvideodec","h264_encoder":"${gst_encoder:-}","controls":"$camera_controls"}
STATE
}

preview_encoder=(
  ! videoflip video-direction=90r
  ! video/x-raw,format=YV12,width="$height",height="$width"
  ! identity drop-allocation=true
  ! "$gst_encoder" target-bitrate=2000000 control-rate=constant periodicity-idr="$camera_fps" interval-intraframes="$camera_fps"
  ! h264parse config-interval=1
)

gst_cmd=(
  gst-launch-1.0 -q -e
  v4l2src device="$camera_device" io-mode=mmap num-buffers=30
  ! image/jpeg,width="$width",height="$height",framerate="$camera_fps/1"
  ! omxmjpegvideodec
  ! video/x-raw,format=YV12,width="$width",height="$height",framerate="$camera_fps/1"
  "${preview_encoder[@]}"
  ! fakesink
)

if [ -n "$gst_encoder" ] && "${gst_cmd[@]}" >"$preflight_log_dir/gstreamer.log" 2>&1; then
  if [ "$mode" = "--preflight" ]; then
    echo "camera_pipeline=gstreamer decoder=omxmjpegvideodec encoder=$gst_encoder raw=YV12 preview=${height}x${width} rotation=clockwise90"
    exit 0
  fi
  rm -rf "$state_dir"
  mkdir -p "$state_dir"
  write_state
  exec gst-launch-1.0 -q -e \
    v4l2src device="$camera_device" io-mode=mmap \
    ! image/jpeg,width="$width",height="$height",framerate="$camera_fps/1" \
    ! omxmjpegvideodec \
    ! video/x-raw,format=YV12,width="$width",height="$height",framerate="$camera_fps/1" \
    ! tee name=t \
    t. ! queue leaky=downstream max-size-buffers=1 \
       ! multifilesink location="$state_dir/frame-%05d.yv12" max-files=2 sync=false \
    t. ! queue leaky=downstream max-size-buffers=1 \
       "${preview_encoder[@]}" \
       ! rtspclientsink location=rtsp://127.0.0.1:8554/camera protocols=tcp
fi

echo "no working GStreamer OMX H.264 pipeline" >&2
[ -s "$preflight_log_dir/gstreamer.log" ] && cat "$preflight_log_dir/gstreamer.log" >&2
exit 1
