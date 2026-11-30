#!/usr/bin/env bash
set -eu

section() {
  printf '\n== %s ==\n' "$1"
}

section release
uname -a
cat /etc/orangepi-release 2>/dev/null || true
tr '\0' '\n' </proc/device-tree/model 2>/dev/null || true
tr '\0' '\n' </proc/device-tree/compatible 2>/dev/null || true

section pwm
for chip in /sys/class/pwm/pwmchip*; do
  [ -e "$chip" ] || continue
  printf '%s target=%s npwm=' "$chip" "$(readlink -f "$chip")"
  cat "$chip/npwm"
done

section pwm-channel
for node in /sys/firmware/devicetree/base/soc@3000000/pwm0@2527010 \
  /proc/device-tree/soc@3000000/pwm0@2527010; do
  [ -d "$node" ] || continue
  printf '%s compatible=' "$node"
  tr '\0' ',' <"$node/compatible" 2>/dev/null || true
  printf ' status='
  tr '\0' '\n' <"$node/status" 2>/dev/null || true
done
sed -n 's/^user_overlays=/user_overlays=/p' /boot/orangepiEnv.txt 2>/dev/null || true

section gpio-lines
if command -v gpioinfo >/dev/null 2>&1; then
  gpioinfo gpiochip0 2>/dev/null | grep -E 'line +(36|38|39|97|98|99|100|140|141):' || true
else
  echo "gpioinfo: missing"
  for chip in /sys/class/gpio/gpiochip*; do
    [ -e "$chip" ] || continue
    printf '%s base=%s ngpio=%s label=%s\n' \
      "$chip" \
      "$(cat "$chip/base" 2>/dev/null)" \
      "$(cat "$chip/ngpio" 2>/dev/null)" \
      "$(cat "$chip/label" 2>/dev/null)"
  done
fi

section interrupts
grep -Ei 'gpio|pinctrl|pwm|dma|npu|risc|remote|rpmsg|e902|irq' /proc/interrupts 2>/dev/null || true

section kernel-classes
find /sys/class -maxdepth 1 -type d \
  \( -name 'pwm' -o -name 'gpio' -o -name 'remoteproc' -o -name 'rpmsg' -o -name 'uio' -o -name 'dma' \) \
  -print 2>/dev/null || true

section e902-feasibility
if [ -d /sys/class/remoteproc ] && [ "$(find /sys/class/remoteproc -mindepth 1 -maxdepth 1 | wc -l)" -gt 0 ]; then
  for r in /sys/class/remoteproc/remoteproc*; do
    [ -e "$r" ] || continue
    printf '%s name=' "$r"; cat "$r/name" 2>/dev/null || true
    printf '%s state=' "$r"; cat "$r/state" 2>/dev/null || true
    printf '%s firmware=' "$r"; cat "$r/firmware" 2>/dev/null || true
  done
else
  echo "remoteproc=empty"
fi
find /sys/class/rpmsg /sys/bus/rpmsg /dev -maxdepth 2 -iname '*rpmsg*' -print 2>/dev/null || true
(zcat /proc/config.gz 2>/dev/null || cat "/boot/config-$(uname -r)" 2>/dev/null || true) |
  grep -E 'CONFIG_(REMOTEPROC|RPMSG|VIRTIO|MAILBOX|SUN.*MSGBOX|SUN.*RPROC|SAMPLE_RPMSG|AW_(REMOTEPROC|RPROC|RPMSG|RPBUF|MSGBOX|SOFT_MSGBOX))' || true
find "/lib/modules/$(uname -r)" -type f 2>/dev/null |
  grep -Ei 'remoteproc|rpmsg|rproc|virtio' || true
if [ -d /root/src/linux-orangepi/bsp/drivers/remoteproc ]; then
  echo "bsp-remoteproc=present"
  find /root/src/linux-orangepi/bsp/drivers/remoteproc -maxdepth 1 -type f -printf '%f\n' 2>/dev/null |
    grep -Ei 'sunxi_rproc|Kconfig|Makefile' | sort || true
fi
find /proc/device-tree -maxdepth 8 \
  \( -iname '*e902*' -o -iname '*risc*' -o -iname '*rproc*' -o -iname '*remote*' -o -iname '*rpmsg*' -o -iname '*rv*' -o -iname '*msgbox*' -o -iname '*mailbox*' \) \
  -print 2>/dev/null | head -200 || true
for node in /proc/device-tree/soc@3000000/msgbox@3004000 \
  /proc/device-tree/soc@3000000/a55_rproc@0; do
  [ -d "$node" ] || continue
  printf 'dt-node=%s compatible=' "$node"
  tr '\0' ',' <"$node/compatible" 2>/dev/null || true
  printf ' status='
  tr '\0' '\n' <"$node/status" 2>/dev/null || true
done
find /lib/firmware /usr/lib/firmware -maxdepth 4 -type f 2>/dev/null |
  grep -Ei 'e902|risc|rproc|rpmsg|remote|sunxi|a733|rv' || true
dmesg 2>/dev/null | grep -Ei 'remoteproc|rpmsg|virtio|e902|riscv|risc-v|rproc' || true

section dev-nodes
ls /dev 2>/dev/null | grep -Ei 'gpio|pwm|rpmsg|remote|uio|npu|ion|dma' || true

section modules
lsmod 2>/dev/null | grep -Ei 'pwm|gpio|counter|remote|rpmsg|dma|npu|sunxi|risc' || true

section device-tree
find /proc/device-tree -maxdepth 6 \
  \( -iname '*pwm*' -o -iname '*dma*' -o -iname '*risc*' -o -iname '*e902*' -o -iname '*remote*' -o -iname '*rpmsg*' -o -iname '*npu*' -o -iname '*pinctrl*' \) \
  -print 2>/dev/null | head -200 || true

section pinmux
if [ -d /sys/kernel/debug/pinctrl ]; then
  grep -H -E 'pin (38 \(PB6\)|99 \(PD3\)|97 \(PD1\)|140 \(PE12\)|141 \(PE13\))' \
    /sys/kernel/debug/pinctrl/*/pinmux-pins \
    /sys/kernel/debug/pinctrl/*/pinconf-pins 2>/dev/null || true
  grep -H -E 'pwm0_(1|3|8)|PD1|PD3|PB6|PE12|PE13' \
    /sys/kernel/debug/pinctrl/*/pinmux-functions 2>/dev/null || true
fi
