# PolyBMS

A modular battery management system for second-life EV/ESS packs - **many slave
protocols, many CAN/serial interfaces, many displays**, on a shared core.

Merge prototype of two lineages:
- `bmw-i3-bms-tcan485` (hpeyerl) - multi-bus CAN acquisition, per-bus slave variant,
  compile-time board table, CANopen SDO server.
- `M5Dial-BMS` (robertwa1974 / hpeyerl) - Tesla / PHEV / Chrysler slave drivers, LVGL UI.

See `docs/ARCHITECTURE.md` for the design and merge staging.

## Build

```bash
pio run -e t_can485     # LilyGo T-CAN485 (classic ESP32, 1 CAN bus)
pio run -e t_2can_fd    # LilyGo T-2CAN-FD (ESP32-S3, TWAI + MCP2518FD)
```

Status: **S1** - skeleton + shared `lib/bms-core` (CAN backends, utils); the headless
app builds on it. Core model / slave drivers / UIs land in S2-S4.

MIT (inherits the TeslaBMS/SimpBMS lineage).
