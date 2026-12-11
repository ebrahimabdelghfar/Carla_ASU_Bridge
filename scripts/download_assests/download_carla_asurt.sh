#!/bin/bash

# go to workspace root
cd "$(dirname "$0")/../.."

URL="https://drive.usercontent.google.com/download?id=1xKxwrp7nacJ1eLOzSwjM1m0HMaH4qT5H&export=download&confirm=t"
TAR_FILE="ASU_RT_Carla.tar.gz"

echo "Download tar..."
wget -q --show-progress --progress=bar:force:noscroll -O "$TAR_FILE" "$URL"

echo "Extract tar to ASU_RT_Carla.tar.gz..."
mkdir -p ASU_RT_Carla
tar -xzf "$TAR_FILE" -C ASU_RT_Carla

echo "Delete tar..."
rm "$TAR_FILE"

echo "Done."
