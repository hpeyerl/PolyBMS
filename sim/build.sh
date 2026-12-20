#!/usr/bin/env bash
# Build the headless M5Dial LVGL simulator. Run from the repo root: sim/build.sh
# LVGL (C) is compiled with gcc into a cached object dir; app code (C++) with g++.
set -euo pipefail
cd "$(dirname "$0")/.."

LVGL=.pio/libdeps/m5dial/lvgl
if [ ! -d "$LVGL" ]; then
    echo "LVGL not found at $LVGL - run 'pio run -e m5dial' once to fetch it." >&2
    exit 1
fi

OUT=sim/polybms_sim
OBJ=sim/.obj
mkdir -p "$OBJ/lvgl"

# Include order: shim (Arduino/EEPROM) + stub (CANManager/WiFiManager/bms_config)
# shadow the real app headers; real UI + bms-core + LVGL behind them.
# -I sim MUST precede -I src: both have an lv_conf.h, and the device's
# src/lv_conf.h is body-disabled (#if 0) - ours must win for LV_CONF_INCLUDE_SIMPLE.
INC=(-I sim/shim -I sim/stub -I sim -I src -I src/display -I lib/bms-core -I "$LVGL")
CONF=(-DLV_CONF_INCLUDE_SIMPLE)
APPDEF=(-DHAS_DISPLAY)   # BmsLvglUi.cpp is #if defined(HAS_DISPLAY)

# ---- LVGL C objects (cached; recompiled only when source is newer) ----------
nlv=0
LVOBJS=()
while IFS= read -r c; do
    o="$OBJ/lvgl/$(echo "$c" | sed 's@[/.]@_@g').o"
    LVOBJS+=("$o")
    if [ ! -f "$o" ] || [ "$c" -nt "$o" ]; then
        gcc -std=c11 -O1 -ffunction-sections -fdata-sections "${CONF[@]}" \
            -I "$LVGL" -I sim -c "$c" -o "$o"
        nlv=$((nlv+1))
    fi
done < <(find "$LVGL/src" -name '*.c')
echo "LVGL: $nlv object(s) (re)compiled, ${#LVOBJS[@]} total."

# ---- app C++ objects (always rebuilt; this is what we iterate) ---------------
APP=(
    sim/main.cpp
    src/display/BmsLvglUi.cpp
    lib/bms-core/model/BMSModule.cpp
    lib/bms-core/pool/PackManager.cpp
    sim/stub/logger_stub.cpp
)
APPOBJS=()
for s in "${APP[@]}"; do
    o="$OBJ/$(echo "$s" | sed 's@[/.]@_@g').o"
    APPOBJS+=("$o")
    g++ -std=c++17 -O1 -g -ffunction-sections -fdata-sections "${CONF[@]}" "${APPDEF[@]}" \
        "${INC[@]}" -c "$s" -o "$o"
done

g++ -Wl,--gc-sections "${APPOBJS[@]}" "${LVOBJS[@]}" -lm -o "$OUT"
echo "built $OUT"
