#!/usr/bin/env bash
set -euo pipefail

state="${A733_BEV_STATE:-/run/a733-bev/state.json}"
for _ in $(seq 1 60); do
  [ -s "$state" ] && break
  sleep 0.5
done
[ -s "$state" ] || { echo "missing $state" >&2; exit 1; }

read -r width height fps frame_bytes header_bytes shm_path < <(python3 - <<'PY' "$state"
import json, sys
data = json.load(open(sys.argv[1]))
print(data["width"], data["height"], data["fps"], data["frame_bytes"], data["header_bytes"], data["shm_path"])
PY
)
fps="${A733_BEV_FPS:-$fps}"

python3 - <<'PY' "$shm_path" "$frame_bytes" "$header_bytes" "$fps" \
| gst-launch-1.0 -q -e fdsrc do-timestamp=true blocksize="$frame_bytes" \
  ! rawvideoparse width="$width" height="$height" format=yv12 framerate="$fps/1" \
  ! queue leaky=downstream max-size-buffers=1 \
  ! omxh264videoenc target-bitrate=1000000 control-rate=constant periodicity-idr="$fps" interval-intraframes="$fps" \
  ! h264parse config-interval=1 \
  ! rtspclientsink location=rtsp://127.0.0.1:8554/bev protocols=tcp
import mmap, os, struct, sys, time
path, frame_bytes, header_bytes, fps = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
period = 1 / fps
next_frame = time.monotonic()
with open(path, "rb") as f:
    mm = mmap.mmap(f.fileno(), header_bytes + frame_bytes, access=mmap.ACCESS_READ)
    while True:
        now = time.monotonic()
        if now < next_frame:
            time.sleep(next_frame - now)
        next_frame = max(next_frame + period, time.monotonic())
        seq = struct.unpack_from("Q", mm, 0)[0]
        if seq:
            frame = mm[header_bytes:header_bytes + frame_bytes]
            if struct.unpack_from("Q", mm, 0)[0] == seq:
                os.write(1, frame)
PY
