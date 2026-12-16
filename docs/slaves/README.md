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
| VW ID.4 / MEB CMU | CAN  | `CSC_VARIANT_VW_MEB`  | [vw-id4.md](vw-id4.md) |
| Chrysler Pacifica | CAN  | `CSC_VARIANT_PACIFICA` | [pacifica.md](pacifica.md) |
| Fiat 500e (1st gen) | CAN | `CSC_VARIANT_FIAT500E` | [fiat-500e.md](fiat-500e.md) |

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
- **Variant numbering.** Real variants are a contiguous low range
  `CSC_VARIANT_MIN..CSC_VARIANT_MAX` (1=Mini-E, 2=BMW i3, 3=VW, 4=Pacifica,
  5=Fiat 500e).
  `CSC_VARIANT_NONE` is `0xFE` (deliberate vehicle-only bus, factory default);
  `CSC_VARIANT_UNSET` is `0xFF` (blank flash). `0x00`, `0xFF`, and any
  unrecognised value normalise to NONE. In the serial console you may type `0`
  as a shorthand for none; the web UI shows a "None" entry.
- **Which bus talks to the vehicle is a separate setting** - see
  [../bus-roles.md](../bus-roles.md). A bus's variant (what it decodes) and its
  vehicle-bus role (where SimpBMS/SDO/charger TX goes) are independent.

## Confidence

Each doc states hardware-confirmed vs unverified. Only BMW i3 is bench-confirmed
here; Mini-E, VW, Pacifica, and Fiat 500e are not yet confirmed on hardware.
Fiat 500e is a cells-only scaffold (no temps/balance yet).
