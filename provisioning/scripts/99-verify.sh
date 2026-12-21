#!/usr/bin/env bash
# Post-setup verification. Run ON THE PI. Read-only: changes nothing.
# Exit status is non-zero if any REQUIRED check fails.
set -uo pipefail

FAIL=0
ok()   { printf '  \033[32m[ ok ]\033[0m %s\n' "$*"; }
bad()  { printf '  \033[31m[FAIL]\033[0m %s\n' "$*"; FAIL=1; }
warn() { printf '  \033[33m[warn]\033[0m %s\n' "$*"; }

echo "== Wheelchair Pi verification =="
echo
echo "-- system"
. /etc/os-release
[ "$(dpkg --print-architecture)" = "arm64" ] && ok "arch arm64" || bad "arch $(dpkg --print-architecture), expected arm64"
ok "$PRETTY_NAME"
ok "model: $(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
ok "kernel $(uname -r)"
MEM=$(awk '/MemTotal/{printf "%.0f", $2/1024}' /proc/meminfo); ok "RAM ${MEM} MB"

echo
echo "-- ROS 2"
if [ -f /opt/ros/jazzy/setup.bash ]; then
  ok "ros-jazzy at /opt/ros/jazzy ($(du -sh /opt/ros/jazzy 2>/dev/null | cut -f1))"
  command -v colcon >/dev/null && ok "colcon present" || bad "colcon missing"
else
  bad "/opt/ros/jazzy/setup.bash missing"
fi

echo
echo "-- CAN"
if ip link show can0 >/dev/null 2>&1; then
  STATE=$(ip -br link show can0 | awk '{print $2}')
  RATE=$(ip -details link show can0 | awk '/bitrate/{print $2}')
  ok "can0 present, state=$STATE, bitrate=${RATE:-unset}"
  [ "${RATE:-0}" = "125000" ] || warn "bitrate is ${RATE:-unset}, chair bus is 125000"
  command -v candump >/dev/null && ok "can-utils present" || bad "can-utils missing"
else
  bad "can0 missing - check the MCP2515 overlay (dmesg | grep -i mcp2515)"
fi

echo
echo "-- shutdown button"
if grep -qa gpio-shutdown /proc/device-tree/soc/*/status 2>/dev/null \
   || ls /proc/device-tree 2>/dev/null | grep -qi shutdown \
   || grep -qa 'gpio-keys\|gpio-shutdown' /sys/firmware/devicetree/base/__symbols__/* 2>/dev/null; then
  ok "gpio-shutdown overlay appears loaded"
else
  warn "could not confirm gpio-shutdown overlay (test the button instead)"
fi

echo
echo "-- USB app volume"
if findmnt -no TARGET /mnt/app >/dev/null 2>&1; then
  ok "/mnt/app mounted from $(findmnt -no SOURCE /mnt/app)"
  ok "space: $(df -h /mnt/app | awk 'NR==2{print $4" free of "$2}')"
  if [ -w /mnt/app ]; then ok "/mnt/app writable"; else bad "/mnt/app not writable"; fi
  grep -q 'nofail' <(findmnt -no OPTIONS /mnt/app) && ok "mounted nofail" \
    || warn "nofail not in effect - a dead USB could block boot"
else
  bad "/mnt/app not mounted"
fi
LOGLINK=/home/bniemann/wheelchair_logs
if [ -L "$LOGLINK" ] && [ "$(readlink -f "$LOGLINK")" = "/mnt/app/bags" ]; then
  ok "~/wheelchair_logs -> /mnt/app/bags (req 9.3.1)"
elif [ -d "$LOGLINK" ]; then
  warn "~/wheelchair_logs is a real dir, not a link: bags would be lost at reboot under overlayroot"
else
  warn "~/wheelchair_logs missing (req 9.3.1 bag destination)"
fi
if swapon --show=NAME --noheadings 2>/dev/null | grep -q '/mnt/app'; then
  ok "swap on USB: $(swapon --show=NAME,SIZE --noheadings | grep /mnt/app | tr -s ' ')"
elif swapon --show --noheadings 2>/dev/null | grep -q .; then
  warn "swap active but NOT on /mnt/app - check it is not on the SD card"
else
  warn "no swap active (colcon build may OOM on 1 GB)"
fi

echo
echo "-- write protection"
if [ -f /etc/overlayroot.conf ] && grep -qE '^\s*overlayroot="?tmpfs' /etc/overlayroot.conf; then
  if findmnt -no OPTIONS / | grep -q '\bro\b' || mount | grep -q 'overlayroot'; then
    ok "overlayroot ACTIVE - root is read-only, power-cut safe"
  else
    warn "overlayroot configured but not active yet - reboot to apply"
  fi
else
  warn "overlayroot not enabled - an unplug can still corrupt the SD"
fi
JS=$(grep -h '^Storage=' /etc/systemd/journald.conf.d/*.conf 2>/dev/null | tail -1)
[ "$JS" = "Storage=volatile" ] && ok "journald volatile" || warn "journald Storage not volatile (${JS:-unset})"

echo
echo "-- SSH access (anti-lockout)"
AK=/home/bniemann/.ssh/authorized_keys
if [ -s "$AK" ]; then ok "authorized_keys: $(grep -c . "$AK") key(s)"; else bad "$AK empty/missing"; fi
systemctl is-enabled ssh >/dev/null 2>&1 && ok "ssh enabled at boot" || bad "ssh not enabled"
grep -qiE '^\s*enable_uart=1' /boot/firmware/config.txt 2>/dev/null \
  && ok "serial console enabled (USB-TTL recovery path)" || warn "enable_uart not set"
systemctl is-active avahi-daemon >/dev/null 2>&1 \
  && ok "avahi up - reachable as $(hostname).local" || warn "avahi not running"

echo
echo "-- workspace"
WS=/mnt/app/ros2_ws
if [ -d "$WS/src" ]; then
  ok "workspace at $WS ($(find "$WS/src" -maxdepth 2 -name package.xml 2>/dev/null | wc -l) packages)"
  [ -f "$WS/install/setup.bash" ] && ok "built (install/setup.bash present)" || warn "not built yet"
else
  warn "no workspace at $WS yet"
fi

echo
if [ "$FAIL" -eq 0 ]; then echo "== all required checks passed =="; else echo "== FAILURES above =="; fi
exit "$FAIL"
