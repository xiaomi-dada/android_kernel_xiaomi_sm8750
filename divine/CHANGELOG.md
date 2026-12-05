# Changelog

## v1.5 (2026-12-02)
- Renamed to Divine Kernel (wakelock blocker now at /sys/module/divine_wakelock,
  settings in /data/adb/divine; GOD Kernel settings are migrated on install)

## v1.4 (2026-12-02)
- BakaSU + SUSFS only: APatch option, volume-key menu and its tools removed
- Smaller zip (18 MB)

## v1.3 (2026-12-02)
- APatch install fixed: kptools is now a fully static arm64 build of KernelPatch 0.13.9
  (the APK's kptools needs Android's linker, which recovery doesn't have)
- Volume keys read by a built-in static key reader (divine-keycheck), so the menu waits on every
  recovery; falls back to getevent, and always shows which key was detected

## v1.2 (2026-12-02)
- Root choice in recovery: Vol UP = BakaSU + SUSFS, Vol DOWN = APatch (default BakaSU after 20s)
- APatch: kernel patched on the phone with KernelPatch from APatch 11289, unique random SuperKey
  per install, shown on screen and saved privately to /data/adb/divine/apatch-superkey.txt
- Divine tweaks work with APatch too (resetprop detection)

## v1.1 (2026-12-02)
- Divine tweaks installed with the kernel (BakaSU boot scripts, config in /data/adb/divine/divine.conf):
  - scheduler statistics off (tracing-only overhead on every context switch)
  - background writeback every 15s instead of 5s (fewer storage wakeups when idle)
  - relaxed lmkd: psi_partial_stall_ms 150, thrashing_limit 200,
    swap_free_low_percentage 10, kill_heaviest_task (fewer background kills)
  - HyperOS memory_standard background killing disabled
  - persistent wakelock blocklist (/data/adb/divine/blocklist.txt, empty by default)
- Kernel Image unchanged from v1.0

## v1.0 (2026-12-02)
- Initial release for Xiaomi 15 (dada), stock HyperOS 4 EEA OS4.0.8.0
- Linux 6.6.144 GKI, BakaSU + SUSFS v2.4.0
- Power-efficient workqueues enabled by default
- Divine wakelock blocker (/sys/module/divine_wakelock/parameters/blocklist)
- Installer: firmware compatibility check, stock /proc/version identity
