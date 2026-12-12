#!/system/bin/sh
# Divine Kernel - runtime tuning (applied after boot so stock init cannot override it)
CONF=/data/adb/divine/divine.conf; LOG=/data/adb/divine/divine.log
[ -f $CONF ] && . $CONF
[ -f /sys/module/divine_wakelock/parameters/blocklist ] || exit 0   # only on Divine kernel
until [ "$(getprop sys.boot_completed)" = 1 ]; do sleep 5; done
sleep 30
if [ "${DIVINE_SCHEDSTATS:-1}" = 1 ]; then echo 0 > /proc/sys/kernel/sched_schedstats && echo "schedstats: off" >> $LOG; fi
if [ "${DIVINE_WRITEBACK:-1}" = 1 ]; then echo 1500 > /proc/sys/vm/dirty_writeback_centisecs && echo "writeback: 15s" >> $LOG; fi
if [ "${DIVINE_BLOCKLIST:-1}" = 1 ] && [ -f /data/adb/divine/blocklist.txt ]; then
  L=$(grep -vE '^[[:space:]]*(#|$)' /data/adb/divine/blocklist.txt | tr -d '\r' | tr '\n' ';')
  echo "$L" > /sys/module/divine_wakelock/parameters/blocklist && echo "blocklist: ${L:-<empty>}" >> $LOG
fi
echo "[$(date)] divine-service done" >> $LOG
