#!/usr/bin/env bash
# Release encodes of the 0.2 films (research/docs/media-0.2-plan.md).
#   release_media.sh [film out dir] [release dir]
# In:  <out>/hero_v1.mp4, <out>/explore_v1.mp4 (film.py masters, crf 16), <out>/banner.jpg (banner.py)
# Out: <release>/astrobot-0.2-hero.mp4, -explore.mp4 (crf 20, for the GitHub release and slides),
#      -hero-720p.mp4, posters, and docs/media/hero-0.2.jpg + demo-0.2.webp in the repo.
set -euo pipefail
SSD=/media/jacoblambert/6c8aadd0-9332-4357-aea4-437b6aadef261/astrobot-lab
OUT=${1:-$SSD/film/out}
REL=${2:-$SSD/release/v0.2.0}
REPO=$(cd "$(dirname "$0")/../../../.." && pwd)
mkdir -p "$REL"
enc() {  # in out crf [scale]
  local vf="format=yuv420p"
  [ -n "${4:-}" ] && vf="scale=$4:flags=lanczos,format=yuv420p"
  nice -n 19 ffmpeg -hide_banner -loglevel error -y -i "$1" -c:v libx264 -preset slow -crf "$3" \
    -vf "$vf" -movflags +faststart -an "$2"
}
enc "$OUT/hero_v1.mp4" "$REL/astrobot-0.2-hero.mp4" 20
enc "$OUT/explore_v1.mp4" "$REL/astrobot-0.2-explore.mp4" 20
enc "$OUT/hero_v1.mp4" "$REL/astrobot-0.2-hero-720p.mp4" 22 1280:720
# posters: the first frame after the title, and the cost-map overview
nice ffmpeg -hide_banner -loglevel error -y -ss 18 -i "$OUT/hero_v1.mp4" -frames:v 1 -q:v 2 "$REL/poster-hero-cloud.jpg"
nice ffmpeg -hide_banner -loglevel error -y -ss 57 -i "$OUT/hero_v1.mp4" -frames:v 1 -q:v 2 "$REL/poster-hero-map.jpg"
nice ffmpeg -hide_banner -loglevel error -y -ss 30 -i "$OUT/explore_v1.mp4" -frames:v 1 -q:v 2 "$REL/poster-explore.jpg"
# README: banner and a 17 s loop (simulator -> LiDAR map -> obstacles), 854 wide, 12 fps (about 5 MB)
cp "$OUT/banner.jpg" "$REPO/docs/media/hero-0.2.jpg"
nice -n 19 ffmpeg -hide_banner -loglevel error -y -ss 12.5 -t 17.0 -i "$OUT/hero_v1.mp4" \
  -vf "fps=12,scale=854:-2:flags=lanczos,fade=t=in:st=0:d=0.4,fade=t=out:st=16.6:d=0.4" \
  -c:v libwebp_anim -lossless 0 -quality 60 -compression_level 6 -loop 0 -an "$REPO/docs/media/demo-0.2.webp"
ls -la "$REL" "$REPO/docs/media"
