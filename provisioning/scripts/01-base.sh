#!/usr/bin/env bash
# Phase 3a: base system + ROS 2 Jazzy. Run ON THE PI, root still writable.
# Idempotent - safe to re-run.
set -euo pipefail

echo "== 01-base: ROS 2 Jazzy on $(. /etc/os-release && echo "$PRETTY_NAME") =="
[ "$(dpkg --print-architecture)" = "arm64" ] || { echo "ERROR: expected arm64" >&2; exit 1; }

if [ -f /etc/overlayroot.conf ] && grep -qE '^\s*overlayroot=(tmpfs|device)' /etc/overlayroot.conf; then
  echo "ERROR: overlayroot is enabled - changes would vanish on reboot." >&2
  echo "       Unlock first (see ../README.md), then re-run." >&2
  exit 1
fi

echo "-- apt universe + upgrade"
sudo add-apt-repository -y universe
sudo apt-get update
sudo apt-get -y full-upgrade

echo "-- build + CAN tooling"
sudo apt-get install -y \
  build-essential git curl ca-certificates \
  can-utils python3-can \
  python3-pip python3-venv

if [ ! -f /etc/apt/sources.list.d/ros2.sources ] && [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
  echo "-- adding ROS 2 apt source"
  ROS_APT_SOURCE_VERSION="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
  [ -n "$ROS_APT_SOURCE_VERSION" ] || { echo "ERROR: could not resolve ros-apt-source version" >&2; exit 1; }
  CODENAME="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")"
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  rm -f /tmp/ros2-apt-source.deb
  sudo apt-get update
else
  echo "-- ROS 2 apt source already present"
fi

echo "-- installing ros-jazzy-ros-base (headless; NOT desktop)"
sudo apt-get install -y \
  ros-jazzy-ros-base \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update || echo "WARNING: rosdep update failed (non-fatal)"

echo
echo "== 01-base done =="
echo "ROS:  $(ls -d /opt/ros/* 2>/dev/null | tr '\n' ' ')"
echo "Size: $(du -sh /opt/ros/jazzy 2>/dev/null | cut -f1)"
echo "Next: 02-usb-app.sh /dev/sdX"
echo
echo "NOTE: after cloning the workspace, resolve its declared dependencies:"
echo "        rosdep install --from-paths src --ignore-src -y"
echo "      ros-base does NOT include can_msgs or joy, and the nodes import"
echo "      can_msgs at startup - skipping this makes L2 launch tests fail"
echo "      with 'Launch stopped before the active tests finished'."
