#!/usr/bin/env bash
# Read-only go/no-go check of the lab PC before a session on the real arm (runbook step 0).
# Changes nothing; prints one line per check and exits 0 only if every MUST check passes.
#
#   scripts/lab_preflight.sh            (at the cell: network checks must pass)
#   KR3_PREFLIGHT_HOME=1 scripts/lab_preflight.sh   (at home: network checks only warn)
set -uo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"
DATA="${KR3_DATA:-/data/kr3}"
CTRL="${KR3_CONTROLLER_IP:-10.10.1.147}"
CLIENT="${KR3_CLIENT_IP:-10.10.1.101}"
IFACE="${KR3_IFACE:-enp7s0}"
HOME_MODE="${KR3_PREFLIGHT_HOME:-0}"
fail=0; warn=0
ok()   { printf '  ok    %s\n' "$*"; }
bad()  { printf '  FAIL  %s\n' "$*"; fail=$((fail + 1)); }
soft() { printf '  warn  %s\n' "$*"; warn=$((warn + 1)); }
net()  { if [ "$HOME_MODE" = 1 ]; then soft "$*"; else bad "$*"; fi; }

echo "software"
head=$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null)
main=$(git -C "$REPO" rev-parse --short origin/main 2>/dev/null)
[ "$head" = "$main" ] && ok "repo at origin/main $head" || soft "repo at $head, origin/main is $main"
[ -z "$(git -C "$REPO" status --porcelain --untracked-files=no)" ] && ok "no local edits" || soft "local edits in $REPO"
for img in kr3:dev; do
  docker image inspect "$img" >/dev/null 2>&1 && ok "image $img" || bad "image $img missing"
done
for p in kr3_bringup kr3_tools kr3_metrics kr3_apps kr3_rsi kr3_supervisor; do
  [ -d "$WS/install/$p" ] && continue; bad "$WS/install/$p missing (colcon build)"; done
[ -d "$WS/install/kr3_tools" ] && ok "workspace $WS installed"
if [ -d "$WS/install/kr3_tools" ]; then
  newest_src=$(git -C "$REPO" log -1 --format=%ct)
  built=$(find "$WS/install/kr3_tools" -type f -printf "%T@\n" 2>/dev/null | sort -n | tail -1 | cut -d. -f1)
  [ "$built" -ge "$newest_src" ] && ok "workspace built after the last commit" \
    || soft "workspace older than the last commit (rebuild: scripts/in_docker.sh \"colcon build\")"
fi
running=$(docker ps --format '{{.Names}}' | grep -c . || true)
[ "$running" -eq 0 ] && ok "no containers running" || soft "$running container(s) running: $(docker ps --format '{{.Names}}' | tr '\n' ' ')"
for f in experiments/hil/L3_stage3.sh experiments/hil/L3S3_analyze.sh krc_files/cell_real/check_clearance.sh \
         krc_files/kr3_rsi60/kr3_rsi60.src krc_files/kr3_rsi20/kr3_rsi20.src; do
  [ -e "$REPO/$f" ] && ok "$f" || bad "$f missing"; done

echo "storage and load"
free_gb=$(df -BG --output=avail "$DATA" 2>/dev/null | tail -1 | tr -dc 0-9)
[ "${free_gb:-0}" -ge 30 ] && ok "$DATA free ${free_gb} GB" || bad "$DATA free ${free_gb:-?} GB (< 30)"
[ -w "$DATA/runs" ] && ok "$DATA/runs writable" || bad "$DATA/runs not writable"
load=$(cut -d' ' -f1 /proc/loadavg)
awk -v l="$load" 'BEGIN{exit !(l < 2)}' && ok "load $load" || soft "load $load (keep the PC idle during blocks)"
t=$(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | sort -n | tail -1)
[ -n "$t" ] && { [ "$t" -lt 75000 ] && ok "CPU $((t / 1000)) C" || soft "CPU $((t / 1000)) C (>= 75)"; }

echo "network (KLI)"
ip link show "$IFACE" >/dev/null 2>&1 && ok "interface $IFACE" || bad "interface $IFACE missing"
carrier=$(cat /sys/class/net/"$IFACE"/carrier 2>/dev/null || echo 0)
[ "$carrier" = 1 ] && ok "$IFACE cable up" || net "$IFACE no carrier (cable to X66 KLI?)"
active=$(nmcli -t -f NAME,DEVICE con show --active 2>/dev/null | awk -F: -v d="$IFACE" '$2 == d {print $1}')
[ "$active" = kuka-kli ] && ok "kuka-kli active on $IFACE" || net "profile on $IFACE: '${active:-none}' (nmcli con up kuka-kli)"
ip -4 addr show "$IFACE" 2>/dev/null | grep -q "inet $CLIENT/" && ok "$IFACE has $CLIENT" || net "$IFACE lacks $CLIENT"
ping -c 2 -W 1 -I "$IFACE" "$CTRL" >/dev/null 2>&1 && ok "controller $CTRL answers" || net "controller $CTRL silent"

echo
if [ "$fail" -eq 0 ]; then echo "GO ($warn warning(s))"; exit 0; fi
echo "NO-GO: $fail failure(s), $warn warning(s)"; exit 1
