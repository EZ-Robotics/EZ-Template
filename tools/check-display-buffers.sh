#!/bin/sh
# Fails if a project with this library and the stock PROS linker script would put LVGL's display
# buffers at an address that isn't a multiple of 4. LVGL loops forever at boot when they aren't.
# Run `make library` first. Needs the PROS ARM toolchain.
set -eu
cd "$(dirname "$0")/.."

archive=bin/EZ-Template.a
[ -f "$archive" ] || { echo "$archive is missing, run 'make library' first"; exit 1; }

project=$(mktemp -d)
trap 'rm -rf "$project"' EXIT
mkdir "$project/bin"
cp -r Makefile common.mk firmware include tools version "$project"
cp "$archive" "$project/firmware/"

# Our linker script places the buffers itself. The one teams get from PROS doesn't.
sed '/display_buffer_/d' firmware/v5-common.ld > "$project/firmware/v5-common.ld"

make -C "$project" IS_LIBRARY=0 ./bin/cold.package.elf > "$project/build.log" 2>&1 || { cat "$project/build.log"; exit 1; }

buffers=$(arm-none-eabi-nm "$project/bin/cold.package.elf" | grep ' display_buffer_') || { echo "found no display buffers, did liblvgl rename them?"; exit 1; }
echo "$buffers"
if echo "$buffers" | grep -qv '^[0-9a-f]*[048c] '; then
  echo "LVGL's display buffers aren't 4 byte aligned, so projects using this library freeze on a black screen."
  echo "Change the size of display_buffer_padding in src/EZ-Template/util.cpp (1 to 3 bytes, or delete it for 0)."
  exit 1
fi
