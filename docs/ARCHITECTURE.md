# PolyBMS architecture

A modular BMS: **heterogeneous modules, fed by heterogeneous sources, rendered by
heterogeneous UIs.** Four independent adapter axes keep the shared "brain" reusable:

- **Slave protocol** - BMW i3 (0x1xx), Mini-E, PHEV, Tesla (serial)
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

## Provenance discipline

Every slave-protocol driver carries its provenance: hardware-confirmed vs
unverified, and the source.
