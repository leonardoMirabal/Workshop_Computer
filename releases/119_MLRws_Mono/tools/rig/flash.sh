#!/bin/sh
# Build (perf by default) and flash over USB: rig reboots the card into its
# bootloader, then the UF2 is copied. Usage: [RATE=28000] [DETAIL=ON] flash.sh [ON|OFF] [src dir]
set -e
V=${1:-ON}; SRC=${2:-$(cd "$(dirname "$0")/../.." && pwd)}; RATE=${RATE:-24000}; DETAIL=${DETAIL:-OFF}
T=$HOME/dev/toolchains; export PATH=$T/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH
B=$T/build/$(echo "$SRC" | md5 -q | cut -c1-8)-$V-$RATE-$DETAIL; D=$B/uf2out
cmake -S "$SRC" -B "$B" -DPICO_SDK_PATH=$T/pico-sdk -DMLR_PERF_PROFILING=$V -DMLR_SAMPLE_RATE_HZ=$RATE -DMLR_PERF_DETAIL=$DETAIL -DCOMPUTERCARD_UF2_DIR=$D >/dev/null 2>&1
rm -f "$D"/*.uf2
if ! cmake --build "$B" -j8 > "$B/build.log" 2>&1; then grep -E "error" "$B/build.log" | head; echo "BUILD FAILED"; exit 1; fi
grep -E "RAM:" "$B/build.log"
UF2=$(ls "$D"/*.uf2)
if [ ! -d /Volumes/RPI-RP2 ]; then
  python3 -c "import sys; sys.path.insert(0,'$(dirname "$0")'); from rig import *; c=connect(5); c.bootloader()"
  for i in $(seq 1 40); do [ -d /Volumes/RPI-RP2 ] && break; sleep 0.25; done
fi
cp "$UF2" /Volumes/RPI-RP2/ && echo "flashed $UF2"
# Open the port inside the card's 2 s boot window so it stays in grid mode.
python3 -c "import sys; sys.path.insert(0,'$(dirname "$0")'); from rig import *; c=connect(30); print('grid mode' if c.counters() else 'no rig reply (perf build? grid mode?)')"
