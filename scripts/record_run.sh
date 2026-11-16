#!/usr/bin/env bash
# Record a simulation run on screen: Gazebo (L1) and RViz side by side, both without side panels
# (rviz_config:=view, the panel-free Gazebo layout of kr3_gz/worlds/kr3_cell.sdf), H.264 at 10 fps.
#
#   scripts/record_run.sh <name> <seconds> <done-regex> <sim.sh launch args...>
#
#   scripts/record_run.sh weld_L1 70 'data: /' kr3_apps welding.launch.xml mode:=gz level:=L1 app_delay:=25
#   scripts/record_run.sh pallet_L2 130 '% success' kr3_apps palletizing.launch.xml mode:=rsisim app_delay:=12
#
# Writes $KR3_DATA/media/<date>/<name>.mp4, <name>_sheet.png (8 frames for review) and
# <name>.log (launch output). Recording starts as soon as the windows are tiled: use app_delay
# so the application starts inside the clip. Needs ffmpeg and libX11 (scripts/host/xwin.c).
set -euo pipefail
[ $# -ge 4 ] || { sed -n 2,13p "$0"; exit 2; }
REPO="$(cd "$(dirname "$0")/.." && pwd)"
name=$1; secs=$2; done_re=$3; shift 3
DATA="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}"
OUT="$DATA/media/$(date +%F)"; mkdir -p "$OUT"
XWIN="${XDG_CACHE_HOME:-$HOME/.cache}/kr3/xwin"
if [ ! -x "$XWIN" ] || [ "$REPO/scripts/host/xwin.c" -nt "$XWIN" ]; then
  mkdir -p "$(dirname "$XWIN")"; cc -O2 -Wall -o "$XWIN" "$REPO/scripts/host/xwin.c" -lX11
fi
SIM="$REPO/scripts/sim.sh"

"$SIM" stop >/dev/null 2>&1 || true
for _ in $(seq 60); do docker ps -aq --filter "name=^kr3-sim$" | grep -q . || break; sleep 1; done
"$SIM" launch "$@" rviz:=true rviz_config:=view >/dev/null

# wait for the windows this level opens (Gazebo only at L1)
need_gz=0; case "$*" in *mode:=gz*) need_gz=1 ;; esac
G=""; R=""
for _ in $(seq 120); do
  R=$("$XWIN" find " - RViz" rviz2 || true)
  [ $need_gz = 1 ] && G=$("$XWIN" find "Gazebo" ign-gazebo-gui || true)
  [ -n "$R" ] && { [ $need_gz = 0 ] || [ -n "$G" ]; } && break
  sleep 1
done
[ -n "$R" ] || { echo "record_run: RViz window did not appear" >&2; exit 1; }
sleep 4  # first frames rendered
# keep the terminal out of the picture, then tile: Gazebo left, RViz right (RViz alone: full width)
T=$("$XWIN" find "" gnome-terminal-server || true)
[ -n "$T" ] && "$XWIN" minimize "$T"
sleep 1
if [ -n "$G" ]; then
  "$XWIN" place "$G" 70 30 925 1040; "$XWIN" place "$R" 995 30 925 1040
else
  "$XWIN" place "$R" 70 30 1850 1040
fi
sleep 2

size=$(xdpyinfo | awk '/dimensions/{print $2}')
ffmpeg -loglevel error -y -f x11grab -framerate 10 -video_size "$size" -i "${DISPLAY:-:0}" -t "$secs" \
  -c:v libx264 -preset veryfast -crf 30 -pix_fmt yuv420p -vf scale=1280:-2 "$OUT/$name.mp4" &
rec=$!
timeout 900 bash -c "until '$SIM' logs 2>&1 | grep -qE '$done_re'; do sleep 3; done" || echo "record_run: '$done_re' not seen" >&2
wait $rec
"$SIM" logs > "$OUT/$name.log" 2>&1 || true
d=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$OUT/$name.mp4")
ffmpeg -loglevel error -y -i "$OUT/$name.mp4" -vf "fps=8/${d%.*},scale=640:-1,tile=4x2" -frames:v 1 "$OUT/${name}_sheet.png"
"$SIM" stop >/dev/null 2>&1 || true   # leave no cell running (an experiment would refuse to start)
[ -n "$T" ] && "$XWIN" raise "$T"
echo "$OUT/$name.mp4 ($(du -h "$OUT/$name.mp4" | cut -f1))"
