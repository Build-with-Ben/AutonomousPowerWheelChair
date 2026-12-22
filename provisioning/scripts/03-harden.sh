#!/usr/bin/env bash
# Phase 4: harden the Pi against unclean power loss. Run ON THE PI.
#
#   ./03-harden.sh                       # everything EXCEPT overlayroot
#   ./03-harden.sh --enable-overlayroot  # the final lockdown step
#
# Split deliberately: run the first form, reboot, confirm the box still works
# and that key-based SSH is solid, and only then lock the root filesystem.
set -euo pipefail

ENABLE_OVERLAY=0
[ "${1:-}" = "--enable-overlayroot" ] && ENABLE_OVERLAY=1

BOOTCFG=/boot/firmware/config.txt
MARKER="# --- wheelchair provisioning (managed) ---"

echo "== 03-harden =="

# --- 1. journald to RAM, size-capped -----------------------------------------
# Under overlayroot every write lands in a tmpfs; on a 1 GB Pi 3B an
# unbounded journal would eat memory. Volatile + capped solves both.
echo "-- journald: volatile, capped"
sudo mkdir -p /etc/systemd/journald.conf.d
sudo tee /etc/systemd/journald.conf.d/00-volatile.conf >/dev/null <<'CONF'
[Journal]
Storage=volatile
RuntimeMaxUse=32M
RuntimeMaxFileSize=8M
CONF

# --- 2. noatime on root -------------------------------------------------------
echo "-- root mount: noatime"
sudo sed -i -E 's#^(LABEL=writable\s+/\s+ext4\s+)([^ \t]+)#\1noatime,\2#' /etc/fstab
grep -E '^LABEL=writable\s+/' /etc/fstab || true

# --- 3. environment: ROS logs and bags onto the USB ---------------------------
echo "-- /etc/profile.d/wheelchair.sh"
sudo tee /etc/profile.d/wheelchair.sh >/dev/null <<'CONF'
# Wheelchair Pi environment. Keeps ROS's write-heavy output off the SD card.
if [ -f /opt/ros/jazzy/setup.bash ]; then
  . /opt/ros/jazzy/setup.bash
fi
export ROS_LOG_DIR=/mnt/app/log
export WHEELCHAIR_WS=/mnt/app/ros2_ws
export WHEELCHAIR_BAGS=/mnt/app/bags
# Set a domain id here if you ever run two ROS graphs on one LAN:
# export ROS_DOMAIN_ID=42
if [ -f /mnt/app/ros2_ws/install/setup.bash ]; then
  . /mnt/app/ros2_ws/install/setup.bash
fi
CONF

# --- 4. config.txt: CAN HAT + shutdown button ---------------------------------
echo "-- $BOOTCFG: CAN overlay, gpio-shutdown, drop i2c_arm"
sudo cp -n "$BOOTCFG" "${BOOTCFG}.orig" 2>/dev/null || true
# GPIO 3 is wanted for the button; nothing here uses I2C.
sudo sed -i -E 's/^\s*dtparam=i2c_arm=on/# dtparam=i2c_arm=on  # disabled: GPIO 3 used by gpio-shutdown/' "$BOOTCFG"
if ! grep -qF "$MARKER" "$BOOTCFG"; then
  sudo tee -a "$BOOTCFG" >/dev/null <<CONF

$MARKER
[all]
dtoverlay=mcp2515-can0,oscillator=8000000,interrupt=25
dtoverlay=gpio-shutdown,gpio_pin=3,active_low=1,gpio_pull=up
enable_uart=1
CONF
else
  echo "   (already applied)"
fi

# --- 5. bring can0 up at boot -------------------------------------------------
echo "-- systemd-networkd unit for can0 @ 125 kbit/s"
sudo tee /etc/systemd/network/80-can0.network >/dev/null <<'CONF'
[Match]
Name=can0

[CAN]
BitRate=125000
# RestartSec left unset: the previous gs_usb adapter did not support
# restart-ms, and silent auto-restart on a chair bus is not wanted.
CONF
sudo systemctl enable systemd-networkd >/dev/null 2>&1 || true

# --- 6. overlayroot (gated) ---------------------------------------------------
if [ "$ENABLE_OVERLAY" -eq 1 ]; then
  echo
  echo "-- LOCKDOWN: enabling overlayroot"

  AK="/home/bniemann/.ssh/authorized_keys"
  if [ ! -s "$AK" ]; then
    echo "ABORT: $AK is missing or empty." >&2
    echo "       Locking root now would leave no key-based way in, and the last" >&2
    echo "       card's authorized_keys was empty for exactly this reason." >&2
    exit 1
  fi
  echo "   authorized_keys: $(wc -l < "$AK") key(s) present"

  if ! findmnt -no TARGET /mnt/app >/dev/null; then
    echo "ABORT: /mnt/app is not mounted - the workspace would live in RAM." >&2
    exit 1
  fi
  echo "   /mnt/app mounted: ok"

  sudo apt-get install -y overlayroot
  sudo tee /etc/overlayroot.conf >/dev/null <<'CONF'
# Root filesystem is mounted read-only with a tmpfs overlay: writes go to RAM
# and are discarded at reboot, so an unclean power cut cannot corrupt the SD.
#
# To make a persistent change:
#   sudo overlayroot-chroot        # writable view of the real root
# To disable for one boot, from another machine edit cmdline.txt on the
# card's system-boot partition and append:  overlayroot=disabled
overlayroot_cfgdisk="disabled"
overlayroot="tmpfs"
CONF
  echo
  echo "   Overlayroot armed. It takes effect on the NEXT REBOOT."
  echo "   After rebooting, verify with: findmnt / ; touch /test-write"
else
  echo
  echo "-- overlayroot NOT enabled (run with --enable-overlayroot when ready)"
fi

echo
echo "== 03-harden done -- reboot to apply =="
