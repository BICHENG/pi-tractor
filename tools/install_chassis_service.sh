#!/usr/bin/env bash
set -euo pipefail

config=/root/config/chassis.ini
boot_env=/boot/orangepiEnv.txt
if [ -f /etc/armbian-release ]; then
  boot_env=/boot/armbianEnv.txt
  if [ ! -f "$boot_env" ]; then
    echo "missing $boot_env" >&2
    exit 1
  fi
fi
kernel_release=${A733_IMAGE_KERNEL_RELEASE:-$(uname -r)}
kernel_dir="/lib/modules/$kernel_release/build"
if [ ! -f "$kernel_dir/Makefile" ]; then
  kernel_dir=/root/src/linux-orangepi
fi
ws_restart=${A733_WS_RESTART:-1}
config_only=${A733_CONFIG_ONLY:-0}
kernel_reload=0
chassisd_restart=0
daemon_reload=0

read_ini_args() {
  python3 - "$1" <<'PY'
import configparser
import sys

config = configparser.ConfigParser()
config.read("/root/config/chassis.ini")
kind = sys.argv[1]
if kind == "counter":
    print("a_gpio={a} b_gpio={b} power_gpio={power}".format(
        a=config.getint("encoder", "a_line"),
        b=config.getint("encoder", "b_line"),
        power=config.getint("encoder", "power_line"),
    ))
elif kind == "pwm":
    print(
        "motor_forward_channel={motor_forward_channel} motor_reverse_channel={motor_reverse_channel} motor_hz={motor_hz} "
        "servo_channel={servo_channel} servo_hz={servo_hz} "
        "servo_min_us={servo_min_us} servo_center_us={servo_center_us} servo_max_us={servo_max_us} "
        "servo_left_limit={servo_left_limit} servo_right_limit={servo_right_limit} "
        "command_timeout_ms={command_timeout_ms}".format(
            motor_forward_channel=config.getint("pwm.motor", "forward_channel"),
            motor_reverse_channel=config.getint("pwm.motor", "reverse_channel"),
            motor_hz=int(config.getfloat("pwm.motor", "hz")),
            servo_channel=config.getint("pwm.steering", "channel"),
            servo_hz=int(config.getfloat("pwm.steering", "hz")),
            servo_min_us=int(config.getfloat("pwm.steering", "min_us")),
            servo_center_us=int(config.getfloat("pwm.steering", "center_us")),
            servo_max_us=int(config.getfloat("pwm.steering", "max_us")),
            servo_left_limit=int(config.getfloat("pwm.steering", "steering_left_limit") * 255 + 0.5),
            servo_right_limit=int(config.getfloat("pwm.steering", "steering_right_limit") * 255 + 0.5),
            command_timeout_ms=config.getint("safety", "command_timeout_ms"),
        )
    )
PY
}

sha() {
  sha256sum "$1" 2>/dev/null | cut -d' ' -f1 || true
}

install_changed() {
  local src=$1
  local dst=$2
  local mode=${3:-0644}
  if [ ! -f "$dst" ] || ! cmp -s "$src" "$dst"; then
    local tmp="${dst}.tmp.$$"
    install -m "$mode" "$src" "$tmp"
    mv "$tmp" "$dst"
    return 0
  fi
  return 1
}

daemon_request() {
  python3 - "$1" <<'PY'
import socket
import sys

with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
    client.connect("/run/a733-chassis.sock")
    client.sendall((sys.argv[1].strip() + "\n").encode("ascii"))
    print(client.recv(4096).decode("utf-8", "replace").strip())
PY
}

safe_unexport_pwm() {
  local chip=$1
  local channel=$2
  local period=$3
  local duty=$4
  local node="$chip/pwm$channel"
  if [ ! -d "$node" ]; then
    echo "$channel" 2>/dev/null >"$chip/export" || return 0
    for _ in $(seq 1 50); do
      [ -d "$node" ] && break
      sleep 0.02
    done
  fi
  if [ -d "$node" ]; then
    echo 0 >"$node/enable" 2>/dev/null || true
    echo "$period" >"$node/period" 2>/dev/null || true
    echo "$duty" >"$node/duty_cycle" 2>/dev/null || true
    echo 0 >"$node/enable" 2>/dev/null || true
    echo "$channel" >"$chip/unexport" 2>/dev/null || true
  fi
}

if [ ! -f "$config" ]; then
  echo "missing $config" >&2
  exit 1
fi

mkdir -p /root/config /root/.cache
counter_args=$(read_ini_args counter)
pwm_args=$(read_ini_args pwm)

if [ "$config_only" = "1" ]; then
  if [ ! -x /root/src/chassisd/chassisd ] ||
     [ ! -f "/lib/modules/$kernel_release/extra/a733_chassis_counter.ko" ] ||
     [ ! -f "/lib/modules/$kernel_release/extra/a733_chassis_pwm.ko" ]; then
    echo "install the chassis service before applying its settings" >&2
    exit 1
  fi
else
  if ! command -v g++ >/dev/null 2>&1 || ! command -v gcc >/dev/null 2>&1 ||
     ! command -v make >/dev/null 2>&1 || ! command -v dtc >/dev/null 2>&1; then
    apt-get update
    DEBIAN_FRONTEND=noninteractive apt-get install -y gcc g++ make device-tree-compiler
  fi

  old_chassisd_hash=$(sha /root/src/chassisd/chassisd)
  make -C /root/src/chassisd
  new_chassisd_hash=$(sha /root/src/chassisd/chassisd)
  if [ "$old_chassisd_hash" != "$new_chassisd_hash" ]; then
    chassisd_restart=1
  fi
fi

overlay_changed=0
mkdir -p /boot/overlay-user
tmp_overlay=$(mktemp)
python3 >"$tmp_overlay" <<'PY'
import configparser

config = configparser.ConfigParser()
config.read("/root/config/chassis.ini")


def period_ns(section: str) -> int:
    hz = config.getfloat(section, "hz")
    if hz <= 0:
        raise SystemExit(f"{section}.hz must be > 0")
    return int(round(1_000_000_000 / hz))


motor_forward_channel = config.getint("pwm.motor", "forward_channel")
motor_reverse_channel = config.getint("pwm.motor", "reverse_channel")
servo_channel = config.getint("pwm.steering", "channel")
motor_period_ns = period_ns("pwm.motor")
servo_period_ns = period_ns("pwm.steering")
channels = []
for channel in (motor_forward_channel, motor_reverse_channel, servo_channel):
    if channel >= 0 and channel not in channels:
        channels.append(channel)
fragments = "\n\n".join(f"""\
    fragment@{index} {{
        target-path = "/soc@3000000/pwm0@{0x2527010 + channel:x}";
        __overlay__ {{
            status = "okay";
        }};
    }};""" for index, channel in enumerate(channels))
pwms = [
    f"<&pwm0 {motor_forward_channel} {motor_period_ns} 0>",
    f"<&pwm0 {motor_reverse_channel} {motor_period_ns} 0>",
]
names = ['"motor_forward"', '"motor_reverse"']
pwms.append(f"<&pwm0 {servo_channel} {servo_period_ns} 0>")
names.append('"servo"')

print("""\
/dts-v1/;
/plugin/;

/ {
%s

    fragment@%d {
        target-path = "/";
        __overlay__ {
            a733_chassis_pwm {
                compatible = "futureeng,a733-chassis-pwm";
                pwms = %s;
                pwm-names = %s;
                status = "okay";
            };
        };
    };
};
""" % (fragments, len(channels), ", ".join(pwms), ", ".join(names)))
PY
if install_changed "$tmp_overlay" /boot/overlay-user/a733-chassis-pwm.dts; then
  overlay_changed=1
fi
rm -f "$tmp_overlay"
if [ ! -f /boot/overlay-user/a733-chassis-pwm.dtbo ] || [ "$overlay_changed" = "1" ]; then
  dtc -@ -I dts -O dtb -o /boot/overlay-user/a733-chassis-pwm.dtbo /boot/overlay-user/a733-chassis-pwm.dts
  overlay_changed=1
fi
if grep -q '^user_overlays=' "$boot_env"; then
  if ! grep -Eq '^user_overlays=([[:blank:]]*[^[:blank:]]+[[:blank:]]+)*[[:blank:]]*a733-chassis-pwm([[:blank:]]|$)' "$boot_env"; then
    sed -i 's/^user_overlays=.*/& a733-chassis-pwm/' "$boot_env"
    overlay_changed=1
  fi
else
  printf '\nuser_overlays=a733-chassis-pwm\n' >>"$boot_env"
  overlay_changed=1
fi

if [ "$config_only" != "1" ]; then
  if [ -f "$kernel_dir/Makefile" ]; then
    for module in a733_chassis_counter a733_chassis_pwm; do
      module_build_log="/root/.cache/${module}-build.log"
      if make -C "/root/src/$module" "KDIR=$kernel_dir" >"$module_build_log" 2>&1; then
        echo "$module=built"
      else
        cat "$module_build_log" >&2
        exit 1
      fi
    done
  elif [ ! -f /root/src/a733_chassis_counter/a733_chassis_counter.ko ] || [ ! -f /root/src/a733_chassis_pwm/a733_chassis_pwm.ko ]; then
    echo "missing kernel headers for $kernel_release and prebuilt chassis modules" >&2
    exit 1
  fi

  mkdir -p "/lib/modules/$kernel_release/extra"
  for module in a733_chassis_counter a733_chassis_pwm; do
    src="/root/src/$module/$module.ko"
    dst="/lib/modules/$kernel_release/extra/$module.ko"
    if install_changed "$src" "$dst"; then
      kernel_reload=1
    fi
  done
  if [ "$kernel_reload" = "1" ]; then
    depmod -a "$kernel_release"
  fi
fi

tmp_modprobe=$(mktemp)
cat >"$tmp_modprobe" <<EOF
options a733_chassis_pwm $pwm_args
options a733_chassis_counter $counter_args
EOF
mkdir -p /etc/modprobe.d
if install_changed "$tmp_modprobe" /etc/modprobe.d/a733-chassis.conf; then
  kernel_reload=1
fi
rm -f "$tmp_modprobe"

tmp_modules=$(mktemp)
cat >"$tmp_modules" <<'EOF'
a733_chassis_pwm
a733_chassis_counter
EOF
mkdir -p /etc/modules-load.d
install_changed "$tmp_modules" /etc/modules-load.d/a733-chassis.conf || true
rm -f "$tmp_modules"
rm -f /etc/a733-chassis.env

for unit in a733-chassis.service a733-chassis-ws.service; do
  if install_changed "/root/systemd/$unit" "/etc/systemd/system/$unit"; then
    daemon_reload=1
    [ "$unit" = "a733-chassis.service" ] && chassisd_restart=1
  fi
done
if [ "${A733_IMAGE_BUILD:-0}" = 1 ]; then
  exit 0
fi
if [ "$daemon_reload" = "1" ]; then
  systemctl daemon-reload
fi

if [ "$overlay_changed" = "1" ] || [ ! -d /sys/firmware/devicetree/base/a733_chassis_pwm ]; then
  echo "a733_chassis_pwm_overlay=needs_reboot"
  echo "next=reboot, then run: python tools/opi.py deploy --install-chassis"
  echo "verify=cat /sys/kernel/a733_chassis_pwm/config && systemctl is-active a733-chassis.service a733-chassis-ws.service"
  systemctl enable a733-chassis.service a733-chassis-ws.service 2>/dev/null || true
  exit 0
fi

start_chassis=(systemctl enable --now a733-chassis.service)
if [ "$config_only" = "1" ]; then
  start_chassis=(systemctl start a733-chassis.service)
  grep -Fxq -- "$pwm_args" /sys/kernel/a733_chassis_pwm/config || kernel_reload=1
else
  systemctl enable a733-chassis.service >/dev/null 2>&1 || true
fi
if [ "$kernel_reload" = "1" ]; then
  read -r motor_forward_channel motor_reverse_channel motor_period servo_channel servo_period < <(python3 - <<'PY'
import configparser

config = configparser.ConfigParser()
config.read("/root/config/chassis.ini")

def period_ns(section):
    return int(round(1_000_000_000 / config.getfloat(section, "hz")))

print(
    config.getint("pwm.motor", "forward_channel"),
    config.getint("pwm.motor", "reverse_channel"),
    period_ns("pwm.motor"),
    config.getint("pwm.steering", "channel"),
    period_ns("pwm.steering"),
)
PY
)
  systemctl stop a733-chassis.service 2>/dev/null || true
  safe_unexport_pwm /sys/class/pwm/pwmchip0 "$motor_forward_channel" "$motor_period" 0
  safe_unexport_pwm /sys/class/pwm/pwmchip0 "$motor_reverse_channel" "$motor_period" 0
  safe_unexport_pwm /sys/class/pwm/pwmchip0 "$servo_channel" "$servo_period" 0
  rmmod a733_chassis_pwm 2>/dev/null || true
  if [ "$config_only" != "1" ]; then
    rmmod a733_chassis_counter 2>/dev/null || true
    modprobe a733_chassis_counter
  fi
  modprobe a733_chassis_pwm $pwm_args
  "${start_chassis[@]}"
elif [ "$chassisd_restart" = "1" ]; then
  systemctl restart a733-chassis.service
elif systemctl is-active --quiet a733-chassis.service && [ -S /run/a733-chassis.sock ]; then
  daemon_request reload_config
else
  "${start_chassis[@]}"
fi
if [ "$config_only" = "1" ] && ! grep -Fxq -- "$pwm_args" /sys/kernel/a733_chassis_pwm/config; then
  echo "the running PWM settings do not match chassis.ini" >&2
  exit 1
fi

if [ "$ws_restart" != "0" ]; then
  systemctl enable a733-chassis-ws.service >/dev/null 2>&1 || true
  systemctl restart a733-chassis-ws.service
fi

for service in a733-chassis.service; do
  if systemctl is-active --quiet "$service"; then
    echo "$service=active"
  else
    echo "$service=$(systemctl is-active "$service" 2>/dev/null || true)" >&2
    systemctl --no-pager --full status "$service" >&2 || true
    exit 1
  fi
done
if [ "$ws_restart" != "0" ]; then
  if systemctl is-active --quiet a733-chassis-ws.service; then
    echo "a733-chassis-ws.service=active"
  else
    echo "a733-chassis-ws.service=$(systemctl is-active a733-chassis-ws.service 2>/dev/null || true)" >&2
    systemctl --no-pager --full status a733-chassis-ws.service >&2 || true
    exit 1
  fi
fi
