#!/bin/bash
set -euo pipefail

# go to workspace root
cd "$(dirname "$0")/../.."

URL="https://drive.usercontent.google.com/download?id=1xKxwrp7nacJ1eLOzSwjM1m0HMaH4qT5H&export=download&confirm=t"
TAR_FILE="ASU_RT_Carla.tar.gz"
trap 'rm -f "$TAR_FILE"' EXIT

echo "Download tar..."
wget -q --show-progress --progress=bar:force:noscroll -O "$TAR_FILE" "$URL"

# Drive answers errors (e.g. "Quota exceeded") with an HTML page and HTTP 200.
if ! gzip -t "$TAR_FILE" 2>/dev/null; then
  echo "Download is not a gzip archive. Google Drive said:" >&2
  grep -o '<title>[^<]*' "$TAR_FILE" | sed 's/<title>/  /' >&2 || true
  exit 1
fi

echo "Extract tar to ASU_RT_Carla..."
mkdir -p ASU_RT_Carla
tar -xzf "$TAR_FILE" -C ASU_RT_Carla

echo "Done."
