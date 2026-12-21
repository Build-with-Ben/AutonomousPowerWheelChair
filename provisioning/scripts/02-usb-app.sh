#!/usr/bin/env bash
# Phase 3b: set up the USB stick that holds the ROS workspace, bags and swap.
# Run ON THE PI.  DESTRUCTIVE - it erases the device you name.
#
#   ./02-usb-app.sh /dev/sda
#
set -euo pipefail

DEV="${1:-}"
MNT=/mnt/app
LABEL=app
SWAP_GB="${SWAP_GB:-2}"

[ -n "$DEV" ] || { echo "usage: $0 /dev/sdX   (run lsblk first)" >&2; exit 1; }
[ -b "$DEV" ] || { echo "ERROR: $DEV is not a block device" >&2; exit 1; }

BASE="$(basename "$DEV")"

# --- refuse to touch anything that is not a plain removable USB disk ---------
case "$BASE" in
  mmcblk*|nvme*) echo "ERROR: $DEV looks like the boot card/NVMe. Refusing." >&2; exit 1;;
  *[0-9]) echo "ERROR: give the whole disk (/dev/sda), not a partition ($DEV)." >&2; exit 1;;
esac

ROOTSRC="$(findmnt -no SOURCE / || true)"
ROOTDISK="$(lsblk -no PKNAME "$ROOTSRC" 2>/dev/null || true)"
[ "$BASE" != "$ROOTDISK" ] || { echo "ERROR: $DEV holds the root filesystem. Refusing." >&2; exit 1; }

REMOVABLE="$(cat "/sys/block/$BASE/removable" 2>/dev/null || echo 0)"
TRAN="$(lsblk -dno TRAN "$DEV" 2>/dev/null || true)"
if [ "$REMOVABLE" != "1" ] && [ "$TRAN" != "usb" ]; then
  echo "ERROR: $DEV is neither removable nor on the USB bus (tran='$TRAN'). Refusing." >&2
  exit 1
fi

echo "== About to ERASE this device =="
lsblk -o NAME,SIZE,TYPE,TRAN,FSTYPE,LABEL,MOUNTPOINT "$DEV"
echo
echo "Everything on $DEV will be destroyed."
read -r -p "Type YES to continue: " CONFIRM
[ "$CONFIRM" = "YES" ] || { echo "Aborted."; exit 1; }

echo "-- unmounting any existing partitions"
for p in $(lsblk -lno NAME "$DEV" | tail -n +2); do
  sudo umount "/dev/$p" 2>/dev/null || true
  sudo swapoff "/dev/$p" 2>/dev/null || true
done

echo "-- partitioning (single GPT partition)"
sudo wipefs -a "$DEV"
sudo sgdisk --zap-all "$DEV" >/dev/null
sudo sgdisk --new=1:0:0 --typecode=1:8300 --change-name=1:"$LABEL" "$DEV" >/dev/null
sudo partprobe "$DEV"; sleep 2

PART="$(lsblk -lno NAME "$DEV" | tail -n +2 | head -1)"
PART="/dev/$PART"
[ -b "$PART" ] || { echo "ERROR: partition did not appear" >&2; exit 1; }

echo "-- mkfs.ext4 on $PART (label=$LABEL)"
# -m0: no root reserve, this is data not a system disk.
sudo mkfs.ext4 -F -m0 -L "$LABEL" "$PART"

echo "-- fstab entry (nofail: a dead/absent USB must never block boot)"
sudo mkdir -p "$MNT"
sudo sed -i "\#^LABEL=$LABEL #d" /etc/fstab
echo "LABEL=$LABEL  $MNT  ext4  defaults,noatime,nofail,x-systemd.device-timeout=10  0  2" \
  | sudo tee -a /etc/fstab >/dev/null
sudo systemctl daemon-reload
sudo mount "$MNT"

echo "-- directory layout"
sudo mkdir -p "$MNT"/{ros2_ws/src,bags,log}
sudo chown -R bniemann:bniemann "$MNT"

# 9.3.1 names ~/wheelchair_logs/ as the rosbag destination. Under overlayroot
# that path lives in the RAM overlay: bags would vanish at reboot and eat into
# 1 GB of memory on the way there. Point it at the USB instead. Created here,
# before lockdown, so the symlink itself persists on the read-only root.
echo "-- ~/wheelchair_logs -> $MNT/bags (req 9.3.1, on persistent storage)"
LOGLINK=/home/bniemann/wheelchair_logs
if [ -L "$LOGLINK" ]; then
  sudo rm -f "$LOGLINK"
elif [ -d "$LOGLINK" ]; then
  sudo cp -an "$LOGLINK"/. "$MNT/bags/" 2>/dev/null || true
  sudo rmdir "$LOGLINK" 2>/dev/null \
    || echo "   WARNING: $LOGLINK is not empty; left as-is, symlink NOT created"
fi
if [ ! -e "$LOGLINK" ]; then
  sudo ln -s "$MNT/bags" "$LOGLINK"
  sudo chown -h bniemann:bniemann "$LOGLINK"
  echo "   linked"
fi

echo "-- ${SWAP_GB}G swapfile on USB (NEVER on the SD - that is the wear we are avoiding)"
if [ ! -f "$MNT/swapfile" ]; then
  sudo fallocate -l "${SWAP_GB}G" "$MNT/swapfile"
  sudo chmod 600 "$MNT/swapfile"
  sudo mkswap "$MNT/swapfile" >/dev/null
fi
sudo sed -i '\#^/mnt/app/swapfile #d' /etc/fstab
echo "$MNT/swapfile  none  swap  sw,nofail  0  0" | sudo tee -a /etc/fstab >/dev/null
sudo swapon "$MNT/swapfile" 2>/dev/null || true

echo
echo "== 02-usb-app done =="
df -h "$MNT" | tail -1
free -h | awk '/Swap/ {print "swap: "$2" total"}'
echo "Next: clone the workspace into $MNT/ros2_ws/src, then 03-harden.sh"
