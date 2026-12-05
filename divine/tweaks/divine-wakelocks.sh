#!/system/bin/sh
# Divine kernel - wakelock report (run as root: su -c sh divine-wakelocks.sh)
# Shows the kernel wakeup sources that kept the phone awake the longest since boot.
echo "Divine wakelock report  |  uptime: $(cut -d' ' -f1 /proc/uptime)s"
echo "blocked so far: $(cat /sys/module/divine_wakelock/parameters/blocked_count 2>/dev/null)"
echo "blocklist: $(cat /sys/module/divine_wakelock/parameters/blocklist 2>/dev/null)"
echo
printf "%-40s %10s %8s %12s\n" NAME AWAKE_ms COUNT PREVENT_ms
for d in /sys/class/wakeup/*; do
  n=$(cat $d/name 2>/dev/null) || continue
  t=$(cat $d/total_time_ms 2>/dev/null); c=$(cat $d/active_count 2>/dev/null); p=$(cat $d/prevent_suspend_time_ms 2>/dev/null)
  [ "${t:-0}" -gt 0 ] && printf "%-40s %10s %8s %12s\n" "$n" "$t" "$c" "$p"
done | sort -k2 -n -r | head -30
