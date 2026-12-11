#!/usr/bin/env bash
# Low-latency live camera stream from the Pi base, for viewing on a PC.
#
# Serves raw H.264 to one viewer at a time on tcp://<pi>:PORT, and restarts after each viewer
# disconnects, so the viewer can be closed and reopened. Ctrl+C stops it.
#
# Latency settings: 60 fps (half the time per frame of the 30 fps default), --flush (send each
# frame as soon as it is encoded), -n (no preview window on the Pi), --denoise cdn_off (less ISP
# work), and a keyframe every second so a viewer can start quickly.
#
# Usage:  base/scripts/cam_stream.sh [--camera 0] [--port 8888] [--fps 60]
#
# View it on the PC (PI = 192.168.137.15, or 127.0.0.1 through `ssh -L 8888:localhost:8888 ...`).
# Most of the delay comes from the viewer's buffering, not from this end, so use one of these:
#   ffplay  (Linux; Windows: `winget install Gyan.FFmpeg`):
#     ffplay -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 \
#            -vf setpts=N/60 tcp://PI:8888
#   mpv     (Linux):
#     mpv --profile=low-latency --untimed --no-cache tcp://PI:8888
#   VLC     (plain VLC buffers 1 s and assumes 25 fps, so frames pile up into seconds of lag):
#     vlc --network-caching=100 --h264-fps=60 --clock-jitter=0 tcp/h264://PI:8888
#     (Windows: & "C:\Program Files\VideoLAN\VLC\vlc.exe" with the same arguments)
# If you change --fps, change the 60 in setpts=N/60 and --h264-fps to match.
#
# For: Base (Raspberry Pi 4 or 5, rpicam-apps). The OV9281 is a mono sensor: the picture is
# grayscale by design.

set -euo pipefail

CAMERA=0
PORT=8888
FPS=60

while [[ $# -gt 0 ]]; do
  case "$1" in
    --camera) CAMERA="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --fps) FPS="$2"; shift 2 ;;
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

PIDFILE="/tmp/cam_stream_${PORT}.pid"
STREAM_PATTERN="rpicam-vid .*--listen -o tcp://0.0.0.0:${PORT}\$"

stop_stream() { pkill -f "$STREAM_PATTERN" 2>/dev/null || true; }

# One stream per port. A run started over `ssh pi '...'` without -t keeps going after the SSH
# session closes and holds the port, so a new run replaces the old one instead of failing to bind.
if [[ -f "$PIDFILE" ]]; then
  old=$(cat "$PIDFILE")
  if [[ "$old" != "$$" ]] && kill -0 "$old" 2>/dev/null; then
    echo "stopping the old stream on port $PORT (pid $old)"
    kill "$old" 2>/dev/null || true
  fi
fi
stop_stream
for _ in $(seq 20); do ss -ltn "sport = :$PORT" | grep -q LISTEN || break; sleep 0.25; done
echo $$ > "$PIDFILE"

trap 'stop_stream; [[ "$(cat "$PIDFILE" 2>/dev/null)" == "$$" ]] && rm -f "$PIDFILE"; exit 0' INT TERM HUP

echo "camera $CAMERA at ${FPS} fps on tcp://0.0.0.0:$PORT (Ctrl+C to stop)"
while true; do
  echo "waiting for a viewer..."
  # rpicam-vid aborts with "failed to send data on socket" whenever the viewer disconnects: that is
  # normal here, so filter it out and keep any other error visible. Run in the background and
  # `wait`, so a TERM/HUP reaches the trap at once instead of after the stream ends.
  LIBCAMERA_LOG_LEVELS='*:ERROR' bash -c 'exec rpicam-vid "$@"' rpicam-vid \
    -v 0 -n --camera "$CAMERA" -t 0 \
    --width 1280 --height 800 --framerate "$FPS" \
    --intra "$FPS" --inline --flush --denoise cdn_off \
    --listen -o "tcp://0.0.0.0:$PORT" 2>&1 \
    | grep --line-buffered -vE 'terminate called after throwing|failed to send data on socket' &
  wait $! || true
  echo "stream ended (viewer left or error above); restarting"
  sleep 0.5
done
