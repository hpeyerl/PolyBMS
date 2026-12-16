# BMW i3 CSC

`CSC_VARIANT_BMWI3` (2). Polled CAN cell-supervision circuit from the BMW i3.

- **Transport:** CAN, 500 kbit/s, standard IDs.
- **Geometry:** 12 cells/module, up to **8 modules/bus** (`BMW_I3_MAX_MODS`;
  the CSC reply ID low nibble is the module address). Packs with >8 i3 modules
  must split across two buses.
- **Poll:** master TX on 0x080-0x08F (`MINIE_CMD_BASE`); CSCs reply on
  0x100-0x1FF.
- **Cells:** type `(id & 0x1F0) >> 4`; cells in type 0x12..0x15 (0x120-0x15F),
  3 cells/frame, little-endian 16-bit raw mV (gated 0 < v < 5000).
- **Temps:** 0x17N = 4 NTC temps (val - 40 degC); 0x16N raw NTC; 0x10N heartbeat.

## Caveats

- Cell IDs 0x120-0x15F **overlap Mini-E** with a different encoding -> never put
  both on one bus.
- 0x130 is also the i3 native wake frame; in this polled mode we do NOT send
  0x130 as wake.
- Active per-cell balancing is supported on i3 CSCs (bleed command to a common
  target).

## Wiring

Standard CSC CAN pair on the bus the board table assigns. No special GPIO.

## Provenance

Decode + command CRC from Tom de Bree / SimpBMS (BMWI3BMS, MIT). **Hardware-
confirmed** (reference EVJ55 pack, 10 modules across 2 buses).
