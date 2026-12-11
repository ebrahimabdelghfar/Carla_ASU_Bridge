#!/bin/bash
# Packs the cooked Silverstone map from ASU_RT_Carla into a tarball for another
# packaged CARLA built from the same source: drop it in that package's Import/
# and run ./ImportAssets.sh. Paths are relative to the package root because
# ImportAssets.sh extracts from there. CARLA finds maps and .xodr files by
# searching Content/ on disk, so loose cooked files load without a repack.
#
# Usage: package_silverstone_map.sh [output.tar.gz] [source_carla_root]
set -euo pipefail

cd "$(dirname "$0")/.."

OUT="$(realpath -m "${1:-Silverstone.tar.gz}")"
SOURCE="${2:-ASU_RT_Carla}"
MAPS=CarlaUE4/Content/Carla/Maps

if [ ! -d "$SOURCE/$MAPS/silverstone" ]; then
  echo "error: $SOURCE has no Silverstone map to pack" >&2
  exit 1
fi

# The OpenDrive/ copy is the one CARLA reads first; it differs from the one
# inside the map folder. The map's materials instance /SimReady/ content, and
# ImportAssets.sh keeps any newer copy the target already has.
tar -czf "$OUT" -C "$SOURCE" \
  "$MAPS/silverstone" \
  "$MAPS/OpenDrive/silverstone.xodr" \
  CarlaUE4/Plugins/Converters/SimReady

echo "Wrote $OUT ($(du -h "$OUT" | cut -f1)). Built from CARLA" \
     "$(cat "$SOURCE/VERSION" 2>/dev/null || echo unknown);" \
     "cooked assets only load in that build."
echo "Copy it to <carla_package>/Import/, run ./ImportAssets.sh there," \
     "restart CARLA, then client.load_world('silverstone')."
