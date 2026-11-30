#!/usr/bin/env bash
set -eu

table=0
if [ "${1:-}" = "--table" ]; then
  table=1
fi

echo "host: $(hostname)"
echo "user: $(whoami)"
echo "kernel: $(uname -r)"
grep -E '^(BOARD|BOARD_NAME|VERSION|IMAGE_TYPE)=' /etc/orangepi-release 2>/dev/null || true

echo
python3 --version
python3 - <<'PY'
try:
    import cv2
except ModuleNotFoundError:
    print("opencv: missing")
else:
    print("opencv:", cv2.__version__)
PY

echo
echo "/dev/gpiochip:"
ls -l /dev/gpiochip* 2>/dev/null || true

echo
echo "gpiochip summary:"
if command -v gpiodetect >/dev/null 2>&1; then
  gpiodetect 2>&1 || true
fi
if command -v gpioinfo >/dev/null 2>&1; then
  if [ "$table" -eq 1 ]; then
    gpioinfo 2>&1 || true
  else
    gpioinfo 2>&1 | awk '/^gpiochip/ || /\[used\]/' || true
  fi
fi

echo
echo "groups:"
id
