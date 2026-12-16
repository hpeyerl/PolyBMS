# Slave variants

One file per supported cell-monitor (CSC/CMU/BMS) type: geometry, bus IDs,
wiring, and caveats. The authoritative decode always lives in
`CANManager::processRxFrame` (CAN variants) or `TeslaSerialSource` (UART);
these docs are the distilled summary.

| Variant | Transport | Const | Doc |
|---|---|---|---|
| BMW i3 CSC        | CAN  | `CSC_VARIANT_BMWI3`    | [bmw-i3.md](bmw-i3.md) |
| BMW Mini-E CSC    | CAN  | `CSC_VARIANT_MINIE`    | [bmw-mini-e.md](bmw-mini-e.md) |
| Tesla BQ76PL536A  | UART | (serial source)       | [tesla.md](tesla.md) |
| VW ID.4 / MEB CMU | CAN  | `CSC_VARIANT_VW`       | [vw-id4.md](vw-id4.md) |
| Chrysler Pacifica | CAN  | `CSC_VARIANT_PACIFICA` | [pacifica.md](pacifica.md) |

## Rules that apply to every CAN variant

- **One variant per bus.** The variant is per-bus NVS config
  (`CANx_VARIANT=n` / web UI / serial console), not compile-time. A bus decodes
  exactly one dialect; frame-ID ranges of different variants overlap, so you
  cannot mix two CAN variants on one wire.
- **All CAN buses run 500 kbit/s** (`CAN_BAUD_RATE`, classic CAN 2.0). Every
  current variant is a 500k bus, so the single global bitrate suits all of them.
- **Topology is compile-time, variant is runtime.** Which buses exist and on
  what controller (TWAI / MCP2515 / MCP2518FD) is the `kBuses[]` board table;
  what each bus talks to is set in the field.
- **Variant range** is `1..CSC_VARIANT_MAX`; `CSC_VARIANT_NONE` (3) is a
  vehicle-only bus that skips all CSC decode.

## Confidence

Each doc states hardware-confirmed vs unverified. i3 and Mini-E are bench-
confirmed; VW and Pacifica are not yet confirmed on hardware here.
