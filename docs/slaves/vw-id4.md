# VW ID.4 / MEB CMU

`CSC_VARIANT_VW_MEB` (3). VW MEB/MQB cell-monitor (ID.4, e-Golf, GTE). Polled.

- **Transport:** CAN, 500 kbit/s. Mixes standard and extended IDs.
- **Geometry:** up to 16 modules; up to **13 cells/module** (modules 1-9; 10-16
  carry up to 12), 3 temps/module.
- **Poll (TX required):** two STANDARD frames on **0x0BA**, 1 ms apart, every
  ~500 ms. The CMUs are silent until polled.
- **Cells:** STANDARD 0x1B0-0x1EE; the ID encodes module AND sub-frame
  (modules 1-9: 0x1B0 + 4*(m-1) + sub; modules 10-16: 0x1D4 + 4*(m-10) + sub).
  4 cells/sub-frame, 12-bit nibble-packed, mV = raw + 1000.
- **Temps:** EXTENDED - type 1 0x1A555401-3F, type 2 (MEB) 0x1A5555F0-FE.
- **Balance status:** EXTENDED (MEB) 0x16A95471-7F, per-cell bleed flags,
  **read-only** here.

## Caveats

- **This bus must be able to TX** - the poll is mandatory, so a passive/listen-
  only tap will see nothing. Assign VW to a writable bus.
- **No active balancing.** polybms reads balance status but does not command VW
  bleed; the balance-command builders exist in `VWProtocol.h` but are unwired
  (polybms has no auto-balancer).
- MEB vs MQB differ in which temp/balstat ID set appears; both are decoded.

## Wiring

Standard CAN pair on a writable bus. No special GPIO.

## Provenance

Ported from Tom de Bree's VWBMSV2 (Simp ECO, MIT, commit 4a6a5b9) via
robertwa1974/M5Dial-BMS. Decoders in `VWProtocol.h`. **Not yet confirmed on
hardware here** - treat scaling as provisional until bench-checked.
