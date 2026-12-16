# Tesla BQ76PL536A CMU

TI BQ76PL536A cell-monitor as used in early Tesla packs. Served by
`TeslaSerialSource`, not a CAN variant - it does not use `CSC_VARIANT_*`.

- **Transport:** UART daisy-chain, **612500 baud, 8N1**, on an ESP32 UART
  peripheral (1 or 2) with explicit RX/TX GPIOs from the board table.
- **Geometry:** 6 cells/module; address space 1..20 (`TESLA_MAX_MODULES`),
  enumerated at startup (wake / renumber / setup / find).
- **Decode:** ADC scaling, Steinhart-Hart temperatures, chain enumeration
  ported from the TeslaBMS lineage.

## Caveats

- UART, not CAN: it coexists with CAN variants (a different bus entirely) rather
  than competing for a bus.
- Daisy-chain enumeration runs at boot; a broken link truncates the chain at the
  last reachable module.

## Wiring

On the M5 Dial, the chain lives on **Grove Port A (GPIO13/15)**. On other boards,
set the UART peripheral and RX/TX pins in the board config. Needs the Tesla
isolated-UART front end between the ESP32 and the module chain.

## Provenance

TeslaBMS protocol; ESP32-S3 UART port via robertwa1974/M5Dial-BMS.
**Hardware-confirmed** on the M5 Dial line.
