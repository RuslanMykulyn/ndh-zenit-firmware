#!/usr/bin/env bash
# Kontrolni preklad NDH_Zenit (a jinych skecu) s nastavenim "VPR Support = Disabled".
#
# Proc: reference/tools/build_check.sh je napevno nastaveny na vychozi "VPR Enabled" (RAM jen 96 kB
# pro data), a NDH_Zenit se tam nevejde (drzi 6 vystrelu v RAM). Tenhle obal vyrobi upravenou
# KOPII reference skriptu (reference/ se nemeni) a spusti ji.
#
# Pouziti:  NRF54_CORE=/cesta/k/nrf54l15clean  firmware/tools/build_check_novpr.sh firmware/NDH_Zenit/NDH_Zenit.ino
#   NRF54_CORE  slozka "nrf54l15clean" z naklonovaneho lolren/nrf54-arduino-core
#               (hardware/nrf54l15clean/nrf54l15clean), nebo z ~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/<verze>
#   arm-none-eabi-g++ musi byt v PATH; kdyz neni, skript zkusi toolchain z Arduino IDE.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REF="$HERE/../../reference/tools/build_check.sh"
[ -f "$REF" ] || { echo "Nenalezeno $REF"; exit 2; }
[ $# -ge 1 ] || { echo "Pouziti: NRF54_CORE=... $0 skec.ino"; exit 2; }

if ! command -v arm-none-eabi-g++ >/dev/null 2>&1; then
  for d in "$HOME"/Library/Arduino15/packages/arduino/tools/arm-none-eabi-gcc/*/bin; do
    [ -x "$d/arm-none-eabi-g++" ] && PATH="$d:$PATH" && echo ">> toolchain z Arduino IDE: $d"
  done
fi
command -v arm-none-eabi-g++ >/dev/null 2>&1 || { echo "arm-none-eabi-g++ nenalezen (viz docs/FIRMWARE.md)"; exit 2; }

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
sed -e 's/-DNRF54L15_CLEAN_VPR_ENABLED=1/-DNRF54L15_CLEAN_VPR_ENABLED=0 -DNRF54L15_CLEAN_VPR_DISABLED/' \
    -e 's/nrf54l15_linker_script\.ld/nrf54l15_linker_script_no_vpr.ld/' \
    -e 's#\$CXXF -Wall -Wextra#${CXXF/-w/} -Wall -Wextra#' \
    "$REF" > "$TMP/build_check_novpr.sh"

# hlavicky vedle skece (protocol.h) se hledaji v jeho slozce
INC=""
for f in "$@"; do INC="$INC:$(cd "$(dirname "$f")" && pwd)"; done
export CPLUS_INCLUDE_PATH="${INC#:}${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
export BUILD_CACHE="${BUILD_CACHE:-/tmp/nrf54_build_cache_novpr}"
bash "$TMP/build_check_novpr.sh" "$@"
