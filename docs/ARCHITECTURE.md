# PolyBMS architecture (merge prototype)

A modular BMS: **heterogeneous modules, fed by heterogeneous sources, rendered by
heterogeneous UIs.** Four independent adapter axes keep the shared "brain" reusable:

- **Slave protocol** - BMW i3 (0x1xx), Mini-E, PHEV, Tesla (serial), Chrysler, ...
- **Transport** - native TWAI, MCP2515-SPI, MCP2518FD-SPI, UART (Tesla)
- **UI** - LVGL display, WiFi/web, serial console (composable, not exclusive)
- **Board** - pins / power / display driver, compile-time per board

## Layout

```
lib/bms-core/        shared, UI- and board-agnostic (a PlatformIO library)
  can/               ICanBackend + TWAI / MCP2515 / MCP2518FD
  CRC8, Logger       utilities
  (coming) model/    BMSModule (variable geometry), BMSModuleManager
  (coming) slaves/   one driver per protocol (i3, mini-e, phev, tesla, chrysler)
  (coming) source/   ModuleSource: CAN dialect vs serial, fills the module pool
  (coming) telemetry/ Victron/SimpBMS TX + SDO server
src/                 the "headless" app (CAN + WiFi/web + serial console)
                     -> becomes apps/headless when a 2nd app (M5Dial) lands
board config         src/board_config.h kBuses[] table, selected by -DBOARD_*
platformio.ini       one env per board; -DMAX_CAN_BUSES=N per env keeps the
                     core lib free of app/board config
```

## Merge staging (prototype)

- **S1 (this)** - mono-repo skeleton; lib/bms-core seeded with CAN backends + utils;
  the headless app builds on it.
- **S2** - move BMSModule / BMSModuleManager into core with VARIABLE module geometry;
  define the `SlaveProtocol` / `ModuleSource` interfaces; port i3 + Mini-E behind them.
- **S3** - port a driver from M5Dial-BMS to prove the interface spans transports:
  Tesla (UART ModuleSource) and/or PHEV (CAN).
- **S4** - add the M5Dial app as a second env (LVGL + display adapter) to prove UI
  composability on the shared core.

## Provenance discipline

Every slave-protocol driver must carry its provenance (hardware-confirmed vs
unverified / source). A fabricated 0x3D1-0x3D8 "native i3" scheme once propagated
repo-to-repo because it looked plausible and was mis-cited; confirmed-vs-hardware
labels prevent a repeat.
