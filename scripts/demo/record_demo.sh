#!/usr/bin/env bash
# Record the live 2-D viewer to an MP4 + GIF (portfolio artifact).
# Requires the sim running (scripts/sim up) and grim + ffmpeg on the host.
#   scripts/demo/record_demo.sh [seconds] [out_dir]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SECS="${1:-50}"
OUT="${2:-$ROOT/docs/img}"
FPS=5
FRAMES="$(mktemp -d /tmp/swarm-rec.XXXXXX)"
mkdir -p "$OUT"

addr=$(hyprctl clients -j | python3 -c 'import sys,json
for c in json.load(sys.stdin):
    if "swarm search" in c.get("title","").lower(): print(c["address"]); break')
[ -n "$addr" ] || { echo "no viewer window found — run scripts/sim up first"; exit 1; }
geo=$(hyprctl clients -j | python3 -c "import sys,json
for c in json.load(sys.stdin):
    if c['address']=='$addr': x,y=c['at']; w,h=c['size']; print(f'{x},{y} {w}x{h}')")
echo "recording window $addr ($geo) for ${SECS}s..."

n=0; end=$((SECS * FPS))
while [ "$n" -lt "$end" ]; do
  grim -g "$geo" "$FRAMES/$(printf '%05d' "$n").png" 2>/dev/null || true
  n=$((n + 1))
  sleep "$(awk "BEGIN{print 1/$FPS}")"
done

echo "assembling..."
ffmpeg -y -loglevel error -framerate "$FPS" -pattern_type glob -i "$FRAMES/*.png" \
  -vf "scale=900:-2:flags=lanczos,format=yuv420p" -c:v libx264 -crf 26 -movflags +faststart \
  "$OUT/swarm-demo.mp4"
ffmpeg -y -loglevel error -framerate "$FPS" -pattern_type glob -i "$FRAMES/*.png" \
  -vf "fps=$FPS,scale=720:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=none" \
  "$OUT/swarm-demo.gif"
rm -rf "$FRAMES"
ls -l "$OUT/swarm-demo.mp4" "$OUT/swarm-demo.gif"
echo "done"
