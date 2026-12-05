#!/bin/bash
# Package Divine kernel (BakaSU + SUSFS) into a recovery-flashable AnyKernel3 zip
set -e
W=$HOME/rom/kernel-god; A=$W/AnyKernel3
VER=${VER:-v1.5}; DATE=$(date -u +%Y%m%d)
BK=$(git -C $W/src/KernelSU describe --tags 2>/dev/null | sed 's/-g[0-9a-f]*$//' || echo BakaSU)
SUSFS=$(grep -m1 '#define SUSFS_VERSION' $W/src/include/linux/susfs.h | cut -d'"' -f2)
BASE=$(make -s -C $W/src kernelversion 2>/dev/null | tail -1)
RELEASE=$(strings $W/out/arch/arm64/boot/Image | grep -m1 "^Linux version " | cut -d" " -f3)
cat > $A/version <<V
 Divine Kernel $VER  ($DATE)
 Base    : Linux $BASE GKI (android15-6.6)
 Root    : BakaSU $BK + SUSFS $SUSFS
 Battery : power-efficient workqueues, wakelock blocker,
           schedstats off, lazy writeback
 Memory  : relaxed lmkd, HyperOS memory_standard off
 Device  : Xiaomi 15 (dada)
V
cat > $A/anykernel.sh <<AK
### AnyKernel3 Ramdisk Mod Script
## osm0sis @ xda-developers
## Divine Kernel installer by Dipsan

### AnyKernel setup
# global properties
properties() { '
kernel.string=Divine Kernel $VER by Dipsan
do.devicecheck=1
do.modules=0
do.systemless=0
do.cleanup=1
do.cleanuponabort=0
device.name1=dada
device.name2=
supported.versions=
supported.patchlevels=
supported.vendorpatchlevels=
'; } # end properties

### AnyKernel install
# boot shell variables
BLOCK=boot;
IS_SLOT_DEVICE=auto;
RAMDISK_COMPRESSION=auto;
PATCH_VBMETA_FLAG=auto;

# import functions/variables and setup patching - see for reference (DO NOT REMOVE)
. tools/ak3-core.sh;

ui_print " " "[Divine] Unpacking boot\$SLOT ...";
split_boot;

# Safety: GKI modules on system_dlkm live in /lib/modules/<release>, so this
# kernel only fits firmware whose stock kernel has exactly this release string.
DIVINE_RELEASE="$RELEASE";
CUR_RELEASE=\$(strings \$SPLITIMG/kernel 2>/dev/null | grep -m1 '^Linux version ' | cut -d' ' -f3);
ui_print "[Divine] Current kernel: \${CUR_RELEASE:-unknown}";
if [ "\$CUR_RELEASE" != "\$DIVINE_RELEASE" ]; then
  ui_print " " "[Divine] Unsupported firmware: this build needs" "  \$DIVINE_RELEASE" "  Flash the matching stock HyperOS first." " ";
  abort "[Divine] Aborted - nothing was changed.";
fi;

ui_print " " "[Divine] Root: BakaSU + SUSFS";

ui_print "[Divine] Summoning Divine kernel ...";
flash_boot;
ui_print "[Divine] boot\$SLOT flashed." " ";

# Divine tweaks (battery / memory), run by BakaSU at boot
if [ -d /data/adb ] || [ -d /data/data/android ]; then
  ui_print "[Divine] Installing Divine tweaks ...";
  # migrate from GOD Kernel (keep the user's config and blocklist)
  if [ -d /data/adb/god ]; then
    mkdir -p /data/adb/divine;
    [ -f /data/adb/god/god.conf ] && [ ! -f /data/adb/divine/divine.conf ] && sed 's/GOD_/DIVINE_/g' /data/adb/god/god.conf > /data/adb/divine/divine.conf;
    [ -f /data/adb/god/blocklist.txt ] && [ ! -f /data/adb/divine/blocklist.txt ] && cp -f /data/adb/god/blocklist.txt /data/adb/divine/;
    rm -rf /data/adb/god;
    ui_print "  migrated settings from GOD Kernel";
  fi;
  rm -f /data/adb/post-fs-data.d/god-props.sh /data/adb/service.d/god-service.sh;
  mkdir -p /data/adb/divine /data/adb/service.d /data/adb/post-fs-data.d;
  [ -f /data/adb/divine/divine.conf ] || cp -f \$AKHOME/divine/divine.conf /data/adb/divine/;
  [ -f /data/adb/divine/blocklist.txt ] || cp -f \$AKHOME/divine/blocklist.txt /data/adb/divine/;
  cp -f \$AKHOME/divine/divine-wakelocks.sh /data/adb/divine/;
  cp -f \$AKHOME/divine/divine-props.sh /data/adb/post-fs-data.d/divine-props.sh;
  cp -f \$AKHOME/divine/divine-service.sh /data/adb/service.d/divine-service.sh;
  chmod 755 /data/adb/post-fs-data.d/divine-props.sh /data/adb/service.d/divine-service.sh /data/adb/divine/divine-wakelocks.sh;
  chmod 644 /data/adb/divine/divine.conf /data/adb/divine/blocklist.txt;
  chcon -R u:object_r:adb_data_file:s0 /data/adb/divine /data/adb/service.d /data/adb/post-fs-data.d 2>/dev/null;
  ui_print "  config: /data/adb/divine/divine.conf";
else
  ui_print "[Divine] /data not accessible - tweaks skipped" "  (decrypt /data in recovery and reflash to add them)";
fi;

ui_print " " "[Divine] Install a BakaSU manager after boot." " ";
ui_print "[Divine] Wakelock blocklist: /data/adb/divine/blocklist.txt";
ui_print "[Divine] Enjoy the battery life - Dipsan" " ";
AK
rm -f $A/Image $A/Image-baka* $A/Image-apatch* $A/kptools.log
cp $W/out/arch/arm64/boot/Image $A/Image
mkdir -p $W/release; Z=$W/release/Divine-Kernel-$VER-dada-$DATE.zip; rm -f $Z $Z.sha256sum
(cd $A && zip -qr9 $Z . -x '.git*' 'README.md' '*placeholder')
sha256sum $Z > $Z.sha256sum
echo "$Z"; ls -lh $Z | awk '{print $5}'; cut -d' ' -f1 $Z.sha256sum
