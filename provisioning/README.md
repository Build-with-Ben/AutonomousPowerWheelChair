# Wheelchair Pi provisioning

Rebuild of the Raspberry Pi **3B** test/deploy host after the SD card failed
on 2026-12-21. Target: ROS 2 **Jazzy** on **Ubuntu Server 24.04 LTS arm64**,
matching CI (`container: ros:jazzy-ros-base`).

## Design

```
microSD              READ-ONLY via overlayroot=tmpfs
  Ubuntu Server 24.04 arm64
  /opt/ros/jazzy                 never written -> an unplug cannot corrupt it

USB stick            read-write, mounted nofail at /mnt/app
  ros2_ws/   workspace (src, build, install)
  bags/      rosbag output  (~/wheelchair_logs symlinks here)
  log/       ROS_LOG_DIR
  swapfile   2 G, for colcon builds on 1 GB of RAM
```

Requirement 9.3.1 names `~/wheelchair_logs/` for rosbags. Under a read-only
root that path is in the RAM overlay, so `02-usb-app.sh` makes it a symlink to
`/mnt/app/bags`: the requirement's path still works, the bags persist, and they
do not consume the Pi's 1 GB. This also makes 9.3.4 (keep >1 GB free) tractable,
since the USB is far larger than the boot card.

The Pi has **no UPS yet**, so there is no safe shutdown on a random unplug.
Read-only root is the software stand-in: with nothing pending to write, a power
cut is a non-event. Failure is also isolated - the SD is immutable and the USB
is expendable, and `nofail` means a corrupt USB still boots.

## Which card to use

The card that died was reformatted and is usable for bring-up, but **a format
does not repair failed NAND**. Its inode table was reading back as erased flash
(`0xFF`) across tens of thousands of inodes, which is a hardware symptom.

Recommended: build on the **spare** card, and keep the reformatted one as
throwaway scratch. If you must use the reformatted one, verify it first:

```bash
sudo badblocks -wsv -b 4096 /dev/sdX     # DESTRUCTIVE, hours, writes 4 patterns
```

Any non-zero bad-block count means retire it.

## Order of operations

Nothing is locked down until the very end, and lockdown is a separate explicit
step. Run, reboot, confirm it still works, *then* lock.

### 0. On this desktop - render the configs

```bash
cd provisioning
cp secrets.env.example secrets.env
openssl passwd -6                 # paste result into secrets.env as PASSWD_HASH
$EDITOR secrets.env               # add WIFI_PSK
./render.sh                       # writes rendered/ (gitignored)
```

`secrets.env` and `rendered/` are gitignored: the repo may be public, so the
WiFi PSK and your key comment must not be committed.

### 1. Flash (you, with rpi-imager)

Image: **Ubuntu Server 24.04.x LTS (64-bit)** for Raspberry Pi.

Simplest path - let Imager's customisation set:
- hostname `rpi-ubuntu-server`
- username **`bniemann`** + a password you will remember
- WiFi (your 2.4 GHz SSID), country US
- **SSH enabled, "Allow public-key authentication only"**, and paste
  `~/.ssh/id_ed25519.pub`

That alone gives passwordless SSH on first boot. The rendered `user-data` /
`network-config` in `rendered/` are the version-controlled equivalent if you'd
rather not retype it - copy them onto the `system-boot` partition after
flashing, plus a `meta-data` containing `instance-id: wheelchair-pi-01`.

> Use one or the other, not both: Imager writes its own `user-data`, so
> copying ours over afterwards replaces its settings.

### 2. First boot and find it

```bash
ping rpi-ubuntu-server.local            # avahi; no more subnet sweeping
ssh bniemann@rpi-ubuntu-server.local
```

Add to `~/.ssh/config` on the desktop for a one-word login:

```
Host wheelchair-pi
    HostName rpi-ubuntu-server.local
    User bniemann
    IdentityFile ~/.ssh/id_ed25519
```

### 3. Provision (root still writable)

```bash
scp -r provisioning/scripts wheelchair-pi:~/
ssh wheelchair-pi
./scripts/01-base.sh                    # apt, can-utils, ROS 2 Jazzy, colcon
lsblk                                   # identify the USB stick
./scripts/02-usb-app.sh /dev/sda        # DESTRUCTIVE - erases that device
git clone https://github.com/Build-with-Ben/AutonomousPowerWheelChair.git \
    /mnt/app/ros2_ws/src
cd /mnt/app/ros2_ws
# Required: ros-base does not ship can_msgs or joy, and the nodes import
# can_msgs at startup. Skip this and the L2 launch tests fail with
# "Launch stopped before the active tests finished".
rosdep install --from-paths src --ignore-src -y
colcon build --parallel-workers 1 --executor sequential   # 1 GB RAM
colcon test --parallel-workers 1 --executor sequential
colcon test-result
./scripts/99-verify.sh
```

### 4. Harden, reboot, verify, *then* lock

```bash
./scripts/03-harden.sh                  # journald, noatime, env, config.txt, can0
sudo reboot
./scripts/99-verify.sh                  # everything green except overlayroot?
./scripts/03-harden.sh --enable-overlayroot
sudo reboot
./scripts/99-verify.sh                  # expect "overlayroot ACTIVE"
```

`--enable-overlayroot` refuses to run if `authorized_keys` is empty or
`/mnt/app` is unmounted. The previous card's `authorized_keys` *was* empty,
which is exactly how you end up locked out of a read-only box.

## Living with a read-only root

Changes to the SD vanish at reboot. To make one stick:

```bash
sudo overlayroot-chroot                 # writable view of the real root
apt install ...                         # or whatever
exit
sudo reboot
```

The workspace on `/mnt/app` is unaffected - normal `git pull` and
`colcon build` work as usual, which is the point of the split.

## If you get locked out

In rough order of convenience:

1. **Serial console.** `enable_uart=1` is set; a USB-TTL adapter on GPIO 14/15
   (pins 8/10) + GND gives a login even with no network.
2. **Password login.** Kept enabled as a fallback, so a lost key is not fatal.
3. **Disable overlayroot from another machine.** Put the SD in the USB reader,
   and on the `system-boot` partition append to `cmdline.txt` (one line, space
   separated):
   ```
   overlayroot=disabled
   ```
   Next boot comes up fully writable. Remove it again afterwards.
4. **Reflash.** Everything needed is in this directory plus the repo.

## Pi 3B notes

- **1 GB RAM**: `colcon build` must use `--parallel-workers 1 --executor
  sequential` or it OOMs on the `wheelchair_msgs` C++ generation. The USB
  swapfile covers the rest.
- **USB 2.0 only**: stick speed is capped ~35 MB/s. Endurance matters, speed
  does not.
- **No onboard power button**: hence the `gpio-shutdown` overlay on GPIO 3
  (pins 5+6), which also wakes a 3B from halt.
- **2.4 GHz WiFi only** - the Pi needs a 2.4 GHz SSID.
- **Different CAN adapter from the bench.** The dev PC uses a gs_usb adapter
  (bxCAN over USB); the Pi uses an MCP2515 HAT (standalone controller over SPI).
  Requirement 10.2.1 no longer demands identical models, but it does require the
  latency of each to be recorded - see `docs/can_adapters.md`.
- **Open question**: whether MCP2515-over-SPI on a 1.2 GHz A53 can meet
  FollowJSM timing (desktop baseline 0.9-1.2 ms completion). Run
  `tools/follow_jsm_probe.py` on the Pi and fill in the Pi row of
  `docs/can_adapters.md` before trusting it to drive the chair.
