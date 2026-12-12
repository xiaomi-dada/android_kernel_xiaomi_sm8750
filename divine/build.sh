#!/bin/bash
# Divine Kernel for Xiaomi 15 (dada) - GKI Image build (BakaSU + SUSFS)
# Usage: CLANG_DIR=/path/to/clang-r510928 divine/build.sh   (from the kernel source root)
set -e
SRC=$(cd "$(dirname "$0")/.." && pwd)
OUT=${OUT:-$SRC/out}
: "${CLANG_DIR:?set CLANG_DIR to AOSP clang-r510928 (prebuilts/clang/host/linux-x86, main-kernel-build-2024)}"
export PATH=$CLANG_DIR/bin:$PATH
# Same build identity as the stock GKI kernel
export KBUILD_BUILD_USER=kleaf KBUILD_BUILD_HOST=build-host KBUILD_BUILD_VERSION=1
export KBUILD_BUILD_TIMESTAMP="Thu Aug 20 09:40:32 UTC 2026"
M="make -C $SRC O=$OUT ARCH=arm64 LLVM=1 LLVM_IAS=1"
$M gki_defconfig
(cd $SRC && ARCH=arm64 scripts/kconfig/merge_config.sh -m -O $OUT $OUT/.config $SRC/divine/divine.fragment)
$M olddefconfig
$M -j"$(nproc)" Image
strings $OUT/arch/arm64/boot/Image | grep -m1 "Linux version"
