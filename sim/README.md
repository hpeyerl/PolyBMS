# M5Dial LVGL simulator (host)

Renders the real `src/display/BmsLvglUi.cpp` on a Linux host so the round-panel
layout can be iterated without flashing hardware. Compiles the UI + `lib/bms-core`
against LVGL 8.4, feeds mock pack data, renders a page into a 240x240 RGB565
buffer, and writes a BMP. Pixels outside the inscribed circle (the round bezel)
are darkened to 25% so content that falls off the glass is obvious.

## Build + run

    pio run -e m5dial        # once, to fetch LVGL into .pio/libdeps/m5dial/lvgl
    sim/build.sh             # builds sim/polybms_sim (LVGL objects are cached)
    sim/polybms_sim module 3 # -> sim/out-module3.bmp
    sim/polybms_sim pack     # -> sim/out-pack.bmp
    sim/polybms_sim settings # -> sim/out-settings.bmp

## How it hangs together

- `shim/` - minimal `Arduino.h` / `EEPROM.h` (String, millis, a no-op Serial).
- `stub/` - host stand-ins for `CANManager.h`, `WiFiManager.h`, `bms_config.h`
  (only the few members the UI reads) and a `Logger::console` stub. These shadow
  the real app headers via include order; `lib/bms-core` is the real code.
- `lv_conf.h` - LVGL config for the host build (16bpp, Montserrat 12/16/20/28),
  matching the device flags in `platformio.ini [env:m5dial]`. `-I sim` precedes
  `-I src` so this wins over the device's body-disabled `src/lv_conf.h`.
- `main.cpp` - globals the UI links against, headless `lv_disp` + flush into a
  framebuffer, mock pack seed, page navigation, BMP writer.

Mock data lives in `seed_mock()` in `main.cpp` - edit it to reproduce a given
on-device state.
