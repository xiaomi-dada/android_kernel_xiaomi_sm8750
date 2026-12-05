# Divine Kernel — Xiaomi 15 (dada)

Custom GKI kernel for the Xiaomi 15 (dada, SM8750) on stock HyperOS, focused on
root hiding and lower idle drain. Crafted by Dipsan.

## Features
- **Linux 6.6.144** GKI (android15-6.6, KMI generation 8), newer than stock 6.6.118
  and fully KMI-compatible with the stock vendor/system_dlkm modules
- **BakaSU** (KernelSU fork) root with **SUSFS v2.4.0** root hiding
- **Power-efficient workqueues** by default (fewer idle-CPU wakeups)
- **Divine wakelock blocker**: stop chosen kernel wakelocks from keeping the phone awake
- Reports the stock kernel identity (`/proc/version` identical to stock)
- **Divine tweaks** (installed with the kernel, run by BakaSU at boot):
  scheduler statistics off, background writeback 5s -> 15s, relaxed low memory
  killer, HyperOS `memory_standard` killing off, persistent wakelock blocklist.
  No CPU frequency caps, no Doze changes, nothing that touches network or alarm wakelocks.

## Requirements
- Unlocked bootloader, a recovery that can flash zips (TWRP/OrangeFox)
- Stock firmware whose kernel is `6.6.118-android15-8-g0908354dac1b-ab16143355-4k`
  (HyperOS 4 EEA OS4.0.8.0). The installer checks this and aborts safely otherwise.

## Install
1. Back up your `boot` partition.
2. Optional test without flashing: `fastboot boot Divine-Kernel-*-boot.img`
3. Flash `Divine-Kernel-*.zip` in recovery, reboot.
4. Install the BakaSU manager: https://github.com/Baka-SU/BakaSU/releases

To go back: restore your `boot` backup (or flash stock `boot.img`).

## Divine tweaks
Config: `/data/adb/divine/divine.conf` (set a line to 0 to disable it, reboot). Log: `/data/adb/divine/divine.log`.
Your config and blocklist are kept when you reflash.
Holding Volume Down during boot (KernelSU safe mode) skips all tweaks for that boot.
Remove the tweaks: `su -c rm -rf /data/adb/divine /data/adb/service.d/divine-service.sh /data/adb/post-fs-data.d/divine-props.sh`

## Wakelock blocker
```
su -c 'cat /sys/module/divine_wakelock/parameters/blocklist'
su -c 'echo "name1;name2" > /sys/module/divine_wakelock/parameters/blocklist'
su -c 'cat /sys/module/divine_wakelock/parameters/blocked_count'
```
For a permanent list, put one name per line in `/data/adb/divine/blocklist.txt` and reboot.
Empty by default. Find drainers with `su -c sh /data/adb/divine/divine-wakelocks.sh` after a night idle. Blocking the wrong wakelock can delay notifications or alarms.

## Build from source
```
git submodule update --init KernelSU
CLANG_DIR=/path/to/clang-r510928 divine/build.sh
```
Toolchain: AOSP `platform/prebuilts/clang/host/linux-x86`, branch `main-kernel-build-2024`, `clang-r510928`.

## Credits
- Kernel source: xiaomi-dada/android_kernel_xiaomi_sm8750 (lineage-24.0), Google ACK, Qualcomm
- BakaSU: https://github.com/Baka-SU/BakaSU
- SUSFS: https://gitlab.com/simonpunk/susfs4ksu (simonpunk)
- AnyKernel3: osm0sis @ xda-developers

Licensed under GPL-2.0 like the Linux kernel.
