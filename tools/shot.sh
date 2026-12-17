#!/usr/bin/env bash
# shot.sh <url-or-file> <out.png> <width> <height>  (headless Chrome screenshot, used to review diagrams/pages)
u="$1"; [[ "$u" != http* && "$u" != file* ]] && u="file://$(realpath "$u")"
timeout 90 google-chrome --headless=new --no-sandbox --disable-gpu --user-data-dir="${TMPDIR:-/tmp}/shot-chrome" \
  --hide-scrollbars --window-size="$3,$4" --screenshot="$2" "$u" >/dev/null 2>&1
