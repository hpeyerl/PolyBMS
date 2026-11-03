# PolyBMS

A modular battery management system for second-life EV/ESS packs - **many slave
protocols, many CAN/serial interfaces, many displays**, on a shared core.

Built from two codebases:
- `bmw-i3-bms-tcan485` (hpeyerl) - multi-bus CAN acquisition, per-bus slave variant,
  compile-time board table, CANopen SDO server.
- `M5Dial-BMS` (robertwa1974) - Tesla / PHEV / Mini-E slave drivers, LVGL UI.

See `docs/ARCHITECTURE.md` for the design.

## Build

```bash
pio run -e t_can485     # LilyGo T-CAN485 (classic ESP32, 1 CAN bus)
pio run -e t_2can_fd    # LilyGo T-2CAN-FD (ESP32-S3, TWAI + MCP2518FD)
```

MIT (inherits the TeslaBMS/SimpBMS lineage).
