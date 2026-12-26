#!/usr/bin/env bash
# Check build of NDH_Zenit (and other sketches) with "VPR Support = Disabled".
#
# Why: reference/tools/build_check.sh is hard-coded to the default "VPR Enabled" (only 96 kB of RAM
# for data), and NDH_Zenit does not fit there (it keeps 6 shots in RAM). This wrapper makes a modified
# COPY of the reference script (reference/ is not changed) and runs it.
#
# Usage:    NRF54_CORE=/path/to/nrf54l15clean  firmware/tools/build_check_novpr.sh firmware/NDH_Zenit/NDH_Zenit.ino
#   NRF54_CORE  the "nrf54l15clean" folder from a cloned lolren/nrf54-arduino-core
#               (hardware/nrf54l15clean/nrf54l15clean), or from ~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/<version>
#   arm-none-eabi-g++ must be in PATH; if not, the script tries the Arduino IDE toolchain.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REF="$HERE/../../reference/tools/build_check.sh"
[ -f "$REF" ] || { echo "Not found: $REF"; exit 2; }
[ $# -ge 1 ] || { echo "Usage: NRF54_CORE=... $0 sketch.ino"; exit 2; }

if ! command -v arm-none-eabi-g++ >/dev/null 2>&1; then
  for d in "$HOME"/Library/Arduino15/packages/arduino/tools/arm-none-eabi-gcc/*/bin; do
    [ -x "$d/arm-none-eabi-g++" ] && PATH="$d:$PATH" && echo ">> toolchain from Arduino IDE: $d"
  done
fi
command -v arm-none-eabi-g++ >/dev/null 2>&1 || { echo "arm-none-eabi-g++ not found (see docs/FIRMWARE.md)"; exit 2; }

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
sed -e 's/-DNRF54L15_CLEAN_VPR_ENABLED=1/-DNRF54L15_CLEAN_VPR_ENABLED=0 -DNRF54L15_CLEAN_VPR_DISABLED/' \
    -e 's/nrf54l15_linker_script\.ld/nrf54l15_linker_script_no_vpr.ld/' \
    -e 's#\$CXXF -Wall -Wextra#${CXXF/-w/} -Wall -Wextra#' \
    "$REF" > "$TMP/build_check_novpr.sh"

# headers next to the sketch (protocol.h) are searched for in its folder
INC=""
for f in "$@"; do INC="$INC:$(cd "$(dirname "$f")" && pwd)"; done
export CPLUS_INCLUDE_PATH="${INC#:}${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
export BUILD_CACHE="${BUILD_CACHE:-/tmp/nrf54_build_cache_novpr}"
bash "$TMP/build_check_novpr.sh" "$@"
