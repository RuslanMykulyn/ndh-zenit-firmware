#!/usr/bin/env bash
# Check build of an Arduino sketch for XIAO nRF54L15 without the Arduino IDE.
# Usage:    NRF54_CORE=/path/to/core  build_check.sh sketch.ino [sketch2.ino ...]
#
# NRF54_CORE = the "nrf54l15clean" folder from a cloned lolren/nrf54-arduino-core repository
#              (contains cores/, variants/, libraries/). The default below is only an example.
# The script:
#  1) emulates the Arduino IDE: inserts function prototypes before the first function (catches struct/typedef order errors),
#  2) compiles the core (objects are cached in $CACHE), the sketch, and links,
#  3) prints the firmware size.
# This is a quick compile check, NOT a replacement for uploading to the board.
set -euo pipefail
P="${NRF54_CORE:-/tmp/core_probe/repo/hardware/nrf54l15clean/nrf54l15clean}"
CACHE="${BUILD_CACHE:-/tmp/nrf54_build_cache}"
[ -d "$P/cores/nrf54l15" ] || { echo "Core not found in $P (set NRF54_CORE)"; exit 2; }
[ $# -ge 1 ] || { echo "Usage: $0 sketch.ino ..."; exit 2; }
C=$P/cores/nrf54l15
L=$P/libraries/Nrf54L15-Clean-Implementation
BF=$P/libraries/Bluefruit52Lib/src
PREF=$P/libraries/Preferences/src
DEF="-DF_CPU=64000000L -DARDUINO=10819 -DARDUINO_XIAO_NRF54L15_CLEAN -DARDUINO_ARCH_NRF54L15CLEAN -DARDUINO_NRF54L15 -DNRF54L15_XXAA -DARDUINO_NRF54_CPU_64M -DNRF54L15_CLEAN_POWER_LOW -DNRF_APPLICATION -DNRF54L15_CLEAN_BLE_ENABLED=1 -DNRF54L15_CLEAN_VPR_ENABLED=1 -DNRF54L15_CLEAN_ZIGBEE_ENABLED=0 -DNRF54L15_CLEAN_ZIGBEE_DISABLED -DNRF54L15_CLEAN_SERIAL_BRIDGE_AUTO -DNRF54L15_CLEAN_OPENTHREAD_CORE_ENABLE=0 -DNRF54L15_CLEAN_MATTER_CORE_ENABLE=0"
INC="-I$C -I$P/variants/xiao_nrf54l15 -I$L/src -I$BF"
[ -d "$PREF" ] && INC="$INC -I$PREF"
PRE="-include $C/CoreVersionGenerated.h -include $C/BuildTargetGuard.h"
ARCH="-mcpu=cortex-m33 -mthumb -mfloat-abi=soft"
CF="-c -Os -ffunction-sections -fdata-sections $ARCH -w"
CXXF="$CF -std=gnu++17 -fpermissive -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-sized-deallocation"
mkdir -p "$CACHE/obj"
SRC_DIRS="$C $P/variants/xiao_nrf54l15 $L/src $BF"
[ -d "$PREF" ] && SRC_DIRS="$SRC_DIRS $PREF"
# 1) core (cached)
if [ ! -f "$CACHE/core.a" ]; then
  echo ">> compiling the core (once, then from cache) ..."
  i=0
  for f in $(find $SRC_DIRS \( -name '*.c' -o -name '*.cpp' -o -name '*.S' \) | sort); do
    i=$((i+1)); o=$CACHE/obj/o$i.o
    case $f in
      *.c)   arm-none-eabi-gcc $CF -std=gnu11 $DEF $PRE $INC "$f" -o "$o" ;;
      *.cpp) arm-none-eabi-g++ $CXXF $DEF $PRE $INC "$f" -o "$o" ;;
      *.S)   arm-none-eabi-gcc -c -x assembler-with-cpp $ARCH $DEF $PRE $INC "$f" -o "$o" ;;
    esac
  done
  rm -f "$CACHE/core.a"; arm-none-eabi-ar rcs "$CACHE/core.a" "$CACHE"/obj/o*.o
fi
S=$L/third_party/nordic_sdc/lib/nrf54l
# 2) sketches
for sk in "$@"; do
  echo "== $sk"
  T=$(mktemp -d)
  python3 -I - "$sk" "$T/sketch.cpp" <<'PY'
import re,sys
src=open(sys.argv[1],encoding='utf-8',errors='replace').read().split('\n')
# Arduino emulation: prototypes of all top-level functions are inserted before the first function.
fn=re.compile(r'^(?!\s)(?!(?:if|for|while|switch|else|return|struct|class|enum|typedef|namespace|union)\b)'
              r'((?:static\s+|inline\s+|const\s+|unsigned\s+|signed\s+|volatile\s+)*[A-Za-z_][\w:<>]*[\s\*&]+[A-Za-z_]\w*\s*\([^;{}]*\))\s*\{?\s*$')
protos=[];first=None;depth=0
for i,l in enumerate(src):
    if depth==0:
        m=fn.match(l)
        if m:
            if first is None: first=i
            protos.append(m.group(1).strip()+';')
    depth+=l.count('{')-l.count('}')
if first is None: first=0
out=['#include <Arduino.h>']+src[:first]+protos+['#line %d'%(first+1)]+src[first:]
open(sys.argv[2],'w').write('\n'.join(out))
PY
  arm-none-eabi-g++ $CXXF -Wall -Wextra $DEF $PRE $INC "$T/sketch.cpp" -o "$T/sketch.o"
  arm-none-eabi-g++ -Wl,--gc-sections $ARCH -T$C/nrf54l15_linker_script.ld --specs=nano.specs --specs=nosys.specs \
    -o "$T/out.elf" "$T/sketch.o" -Wl,--start-group "$CACHE/core.a" $S/libsoftdevice_controller_multirole.a $S/libmpsl_fem_common.a $S/libmpsl.a -lm -lstdc++ -Wl,--end-group
  arm-none-eabi-size "$T/out.elf"
  echo "   OK: $sk"
  rm -rf "$T"
done
