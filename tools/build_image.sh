#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -ne 4 ] || [ "$(id -u)" -ne 0 ] || [ "$(uname -m)" != aarch64 ]; then
  echo 'Usage on an ARM64 Linux host: sudo unshare --mount --propagation private bash tools/build_image.sh BASE.img.xz BASE_SHA256 OUTPUT_DIR BUILD_IMAGE' >&2
  exit 2
fi

source_repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
archive=$(realpath -- "$1")
output_dir=$(realpath -m -- "$3")
build_image=$4
if [ "$build_image" != true ] && [ "$build_image" != false ]; then
  echo 'BUILD_IMAGE must be true or false' >&2
  exit 2
fi
kernel_release=6.6.98-vendor-sun60iw2
scratch=$(mktemp -d "${RUNNER_TEMP:-/tmp}/pi-tractor-image.XXXXXX")
root="$scratch/mount"
mkdir -- "$root"

unmount_image() {
  for target in run dev proc; do
    if mountpoint -q "$root/$target"; then
      umount -- "$root/$target"
    fi
  done
  if mountpoint -q "$root"; then
    umount -- "$root"
  fi
}

cleanup() {
  if unmount_image; then
    rm -rf -- "$scratch"
  fi
}
trap cleanup EXIT

python3 "$source_repo/tools/image_layout.py" split "$archive" "$2" "$scratch"
truncate -s 5G "$scratch/root.ext4"
e2fsck -pf "$scratch/root.ext4"
resize2fs "$scratch/root.ext4"
mount -o loop "$scratch/root.ext4" "$root"
grep -Fxq 'BOARD=orangepizero3w' "$root/etc/armbian-release"

mount -t proc -o nosuid,nodev,noexec proc "$root/proc"
mount -t tmpfs -o mode=0755,nosuid tmpfs "$root/dev"
for spec in 'null 1 3' 'zero 1 5' 'random 1 8' 'urandom 1 9' 'tty 5 0'; do
  read -r name major minor <<< "$spec"
  mknod -m 0666 "$root/dev/$name" c "$major" "$minor"
done
ln -s /proc/self/fd "$root/dev/fd"
mount -t tmpfs -o mode=0755,nosuid,nodev tmpfs "$root/run"

guest() {
  chroot "$root" "$@"
}
guest test -f "/lib/modules/$kernel_release/build/Makefile"

if [ -e "$root/usr/sbin/policy-rc.d" ] || [ -L "$root/usr/sbin/policy-rc.d" ]; then
  mv "$root/usr/sbin/policy-rc.d" "$scratch/policy-rc.d"
fi
printf '#!/bin/sh\nexit 101\n' > "$root/usr/sbin/policy-rc.d"
chmod 0755 "$root/usr/sbin/policy-rc.d"
mv "$root/etc/resolv.conf" "$scratch/stock-resolv.conf"
cp -L /etc/resolv.conf "$root/etc/resolv.conf"

cat > "$root/run/pi-tractor-build.sources" <<'EOF'
Types: deb
URIs: https://ports.ubuntu.com/ubuntu-ports
Suites: resolute resolute-updates resolute-security
Components: main universe
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
guest_apt() {
  guest /usr/bin/env DEBIAN_FRONTEND=noninteractive apt-get \
    -o Dir::Etc::sourcelist=/run/pi-tractor-build.sources -o Dir::Etc::sourceparts=- \
    -o Acquire::Retries=2 -o Acquire::Languages=none "$@"
}
guest_apt -q update
mapfile -t packages < "$source_repo/tools/image-packages.txt"
guest_apt -qy install --no-install-recommends "${packages[@]}"
guest_apt clean
rm -f "$root/etc/resolv.conf"
mv "$scratch/stock-resolv.conf" "$root/etc/resolv.conf"
rm -f "$root/usr/sbin/policy-rc.d"
if [ -e "$scratch/policy-rc.d" ] || [ -L "$scratch/policy-rc.d" ]; then
  mv "$scratch/policy-rc.d" "$root/usr/sbin/policy-rc.d"
fi

git_command=(git -c "safe.directory=$source_repo" -C "$source_repo")
revision=$("${git_command[@]}" rev-parse HEAD)
repo="$root/opt/pi-tractor"
mkdir -p "$repo"
"${git_command[@]}" archive HEAD | tar --no-same-owner -xf - -C "$repo"
install -d "$root/root/"{config,src,systemd,webui,cvpilot}
install -m 0644 "$repo/config/chassis.ini" "$root/root/config/chassis.ini"
for folder in chassisd kernel/a733_chassis_pwm kernel/a733_chassis_counter; do
  destination="$root/root/src/${folder##*/}"
  install -d "$destination"
  install -m 0644 "$repo/$folder/Makefile" "$destination"
  find "$repo/$folder" -maxdepth 1 -type f \( -name '*.c' -o -name '*.cpp' -o -name '*.h' \) \
    -exec install -m 0644 -t "$destination" -- {} +
done
for script in a733_chassis_ws.py a733_camera_stream.sh a733_bev_stream.sh a733_ros_adapter.sh install_camera.sh install_chassis_service.sh; do
  install -m 0755 "$repo/tools/$script" "$root/root/$script"
done
install -m 0644 "$repo/ros2/a733_chassis/a733_chassis_node.py" "$root/root/a733_chassis_node.py"
install -m 0644 "$repo/webui/index.html" "$root/root/webui/index.html"
install -m 0644 "$repo/cvpilot/"*.py "$repo/cvpilot/cvpilot_config.json" "$root/root/cvpilot/"
install -m 0755 "$repo/cvpilot/run.sh" "$root/root/cvpilot/run.sh"
find "$repo/systemd" -maxdepth 1 -type f -exec install -m 0644 -t "$root/root/systemd" -- {} +

guest /usr/bin/env A733_IMAGE_BUILD=1 A733_IMAGE_KERNEL_RELEASE="$kernel_release" /bin/bash /root/install_chassis_service.sh
guest /root/src/chassisd/chassisd --config /root/config/chassis.ini --self-check
for module in a733_chassis_counter a733_chassis_pwm; do
  modinfo -F vermagic "$root/lib/modules/$kernel_release/extra/$module.ko" | grep -F "$kernel_release" >/dev/null
done
fdtoverlay -i "$root/boot/dtb-$kernel_release/allwinner/sun60i-a733-orangepi-zero3w.dtb" \
  -o "$scratch/checked.dtb" "$root/boot/overlay-user/a733-chassis-pwm.dtbo"
for channel in 1 3 8; do
  test "$(fdtget -t s "$scratch/checked.dtb" "/soc@3000000/pwm0@252701$channel" status)" = okay
done

media_url=https://github.com/bluenviron/mediamtx/releases/download/v1.19.2/mediamtx_v1.19.2_linux_arm64.tar.gz
curl -fLsS --retry 2 "$media_url" -o "$scratch/mediamtx.tar.gz"
printf '%s  %s\n' 562f419912a8668c18216a9e8c95359ec82fbb754e4a44e2953ef62b98eec688 "$scratch/mediamtx.tar.gz" | sha256sum -c --status
tar -xOf "$scratch/mediamtx.tar.gz" mediamtx > "$root/usr/local/bin/mediamtx"
chmod 0755 "$root/usr/local/bin/mediamtx"
guest /usr/bin/env A733_IMAGE_BUILD=1 /bin/bash /root/install_camera.sh
guest /usr/bin/env A733_IMAGE_BUILD=1 /bin/bash /opt/pi-tractor/tools/install_wifi.sh /opt/pi-tractor/tools /opt/pi-tractor/systemd
install -D -m 0755 "$repo/tools/a733_updater.py" "$root/usr/local/lib/a733-update/a733_updater.py"
install -m 0644 "$repo/systemd/a733-update-"* "$root/etc/systemd/system/"
install -D -m 0644 "$repo/systemd/a733-wifi-ap@.service.d/update.conf" \
  "$root/etc/systemd/system/a733-wifi-ap@.service.d/update.conf"
systemctl --root="$root" enable a733-chassis.service a733-chassis-ws.service mediamtx.service a733-cvpilot.service \
  a733-wifi.service a733-update-check.timer a733-update-apply.service

cmp "$repo/config/chassis.ini" "$root/root/config/chassis.ini"
guest netplan generate
test "$(guest netplan get wifis)" = null
test ! -e "$root/usr/bin/tailscale"
printf '%s\n' "$revision" > "$root/etc/pi-tractor-revision"
image_id=$(python3 "$source_repo/tools/build_update_bundle.py" compatibility "$repo" "$2")
printf '%s\n' "$image_id" > "$root/etc/pi-tractor-image-compatibility"
mkdir -p -- "$output_dir"
python3 "$source_repo/tools/build_update_bundle.py" bundle "$root" "$revision" "$image_id" "$output_dir"

unmount_image
if [ "$build_image" = true ]; then
  e2fsck -fn "$scratch/root.ext4"
  output="$output_dir/pi-tractor-orangepizero3w-ubuntu26.04-${revision:0:12}.img.xz"
  python3 "$source_repo/tools/image_layout.py" pack "$scratch" "$output"
  printf '%s\n' "$image_id" > "$output_dir/pi-tractor-image-compatibility.txt"
  chmod 0644 "$output" "$output.sha256" "$output_dir/pi-tractor-image-compatibility.txt"
fi
chmod 0644 "$output_dir/pi-tractor-update-$revision.tar.xz"
