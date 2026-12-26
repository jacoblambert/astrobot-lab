#!/usr/bin/env bash
# Render SVG or HTML files to PNG with headless Chrome (SCALE=2 by default for retina).
# An SVG is inlined into a zero-margin HTML page so its web fonts load; HTML pages render at
# WIDTH x HEIGHT (default 1920 x 1080).
#   research/tools/media/render_png.sh docs/media/gate_results.svg [more files...]
set -euo pipefail
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
for f in "$@"; do
  abs=$(readlink -f "$f")
  out="${abs%.*}.png"
  if [[ "$f" == *.svg ]]; then
    w=$(head -1 "$abs" | grep -o 'width="[0-9]*"' | grep -o '[0-9]*')
    h=$(head -1 "$abs" | grep -o 'height="[0-9]*"' | grep -o '[0-9]*')
    page="$tmp/$(basename "${abs%.*}").html"
    { echo '<!doctype html><meta charset="utf-8"><style>html,body{margin:0;background:#0d0f17}svg{display:block}</style>'
      cat "$abs"; } > "$page"
  else
    w=${WIDTH:-1920}; h=${HEIGHT:-1080}; page="$abs"
  fi
  google-chrome --headless=new --disable-gpu --hide-scrollbars --force-device-scale-factor="${SCALE:-2}" \
    --virtual-time-budget=5000 --window-size="$w,$((h + 200))" --screenshot="$out" "file://$page" >/dev/null 2>&1
  # headless Chrome's viewport is shorter than the window: render taller, crop to the page size
  python3 -c "import sys; from PIL import Image; s=float(sys.argv[2]); im=Image.open(sys.argv[1]); \
im.crop((0, 0, round(int(sys.argv[3]) * s), round(int(sys.argv[4]) * s))).save(sys.argv[1])" \
    "$out" "${SCALE:-2}" "$w" "$h"
  echo "$out"
done
