#!/usr/bin/env bash
set -eo pipefail

. /etc/os-release
case "${VERSION_CODENAME:-}" in
  resolute) distro=lyrical ;;
  *) distro=humble ;;
esac
setup="/opt/ros/$distro/setup.bash"
if [ ! -r "$setup" ]; then
  echo "missing ROS 2 setup $setup (install ros-$distro-ros-base)" >&2
  exit 1
fi
. "$setup"

if [ "${1:-}" = "--check" ]; then
  exec python3 -c 'import rclpy; import std_msgs.msg'
fi
exec python3 "$HOME/a733_chassis_node.py" "$@"
