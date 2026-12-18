#!/usr/bin/env bash
# Builds the web-sized photos, video stills and short clips used by the README,
# the docs and the website from my original phone photos and recordings.
# Nothing is retouched: frames are only scaled, cropped and re-encoded.
#
#   MEDIA_SRC=/path/to/Hexacopter bash tools/prepare_media.sh
#
# Needs ImageMagick (convert) and ffmpeg.
set -euo pipefail
SRC="${MEDIA_SRC:-$HOME/Documents/Hexacopter}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
IMG="$ROOT/assets/img/photos"
VID="$ROOT/assets/video"
mkdir -p "$IMG" "$VID"

photo() {  # photo <source> <name> <width>
  convert "$SRC/$1" -auto-orient -resize "$3x>" -strip -quality 70 "$IMG/$2.webp"
}
still() {  # still <video> <time_s> <name> <width> [crop]
  local vf="scale=$4:-2"; [ -n "${5:-}" ] && vf="$5,scale=$4:-2"
  ffmpeg -v error -nostdin -ss "$2" -i "$SRC/$1" -frames:v 1 -vf "$vf" -y "/tmp/still_$3.png"
  convert "/tmp/still_$3.png" -strip -quality 80 "$IMG/$3.webp"; rm -f "/tmp/still_$3.png"
}
clip() {   # clip <video> <start_s> <duration_s> <name> <height>
  ffmpeg -v error -nostdin -ss "$2" -t "$3" -i "$SRC/$1" -an -vf "scale=-2:$5,fps=30" \
    -c:v libx264 -profile:v high -pix_fmt yuv420p -crf 33 -preset slow -movflags +faststart -y "$VID/$4.mp4"
  ffmpeg -v error -nostdin -ss 0.5 -i "$VID/$4.mp4" -frames:v 1 -y "/tmp/poster_$4.png"
  convert "/tmp/poster_$4.png" -strip -quality 75 "$VID/$4-poster.webp"; rm -f "/tmp/poster_$4.png"
}

# Photos (Samsung phone + WhatsApp copies, July and August 2026)
photo "IMG-20260807-WA0016.jpg" field-side       1200
photo "IMG-20260807-WA0027.jpg" top-view         1200
photo "IMG-20260807-WA0012.jpg" field-low        1200
photo "20260704_184305.jpg"     first-flight-below 1200
photo "20260704_184300.jpg"     first-flight-field 1200

# Stills from the 28 Aug marker-flight recordings (4K phone video)
still "28 Aug/pagla ghora.mp4" 18   hover-payload-over-marker 1920
still "28 Aug/pagla ghora.mp4" 18   hover-payload-over-marker-sm 960
still "28 Aug/delete.mp4"      3    payload-on-marker-after-drop 1600
still "28 Aug/delete(1).mp4"   29.5 payload-descent-over-marker 1600
# Screen recordings
still "Simulation/Multirotor/Multirotor_Precision_Landing.mp4" 18 sim-gazebo-qgc 1600
still "GUI/Screencast from 2026-09-02 15-22-36.mp4" 5 gcs-dashboard 1600

# Short silent clips for the website (originals are much longer and 4K)
clip "28 Aug/pagla ghora.mp4" 8 12 field-payload-hover 540
clip "Simulation/Multirotor/Multirotor_Precision_Landing.mp4" 0 22 sim-precision-landing 600
clip "Autonomous/Landing/VID-20260814-WA0014.mp4" 94 16 field-descent-14aug 540
echo "done"; du -sh "$IMG" "$VID"
