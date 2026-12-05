#!/system/bin/sh
# Divine Kernel - early properties (post-fs-data, before lmkd and the framework start)
CONF=/data/adb/divine/divine.conf; LOG=/data/adb/divine/divine.log
[ -f $CONF ] && . $CONF
[ -f /sys/module/divine_wakelock/parameters/blocklist ] || exit 0   # only on Divine kernel
RP=; for c in /data/adb/ksu/bin/resetprop; do [ -x $c ] && RP=$c && break; done
[ "$RP" ] || RP="/data/adb/ksud resetprop"
echo "[$(date)] divine-props start" > $LOG
if [ "${DIVINE_LMKD:-1}" = 1 ]; then
  $RP -n ro.lmk.psi_partial_stall_ms 150
  $RP -n ro.lmk.thrashing_limit 200
  $RP -n ro.lmk.swap_free_low_percentage 10
  $RP -n ro.lmk.kill_heaviest_task true
  echo "lmkd: relaxed" >> $LOG
fi
if [ "${DIVINE_MEMSTD:-1}" = 1 ]; then
  $RP -n persist.sys.memory_standard.enable false
  echo "memory_standard: off" >> $LOG
fi
