# BMW Mini-E CSC

`CSC_VARIANT_MINIE` (1). Polled CAN cell-supervision circuit from the BMW
Mini-E. Family resemblance to i3 but NOT interchangeable.

- **Transport:** CAN, 500 kbit/s, standard IDs.
- **Geometry:** 12 cells/module, 3 cells/sub-frame; up to 8 modules/bus
  (reply ID low nibble = module address).
- **Poll:** master TX on 0x080-0x08F (shared `MINIE_CMD_BASE` with i3).
- **Cells:** type `(id & 0x0F0) >> 4`; cells in type 2..5 (0x120-0x15F),
  3 cells/frame, value = lo + (hi & 0x3F) * 256 mV (gated hi < 0x40).
- **Temps:** 0x170-0x17F: data[0], data[1] each minus 40 degC.

## Caveats

- Cell IDs 0x120-0x15F **overlap i3** with a different type field and encoding
  -> one variant per bus.
- Shares the 0x080 command base and 0x170 temp range with i3; the distinguishing
  difference is the cell TYPE field and cell encoding only.

## Wiring

Standard CSC CAN pair on the assigned bus. No special GPIO.

## Provenance

Decode from Tom de Bree / SimpBMS lineage (MIT). **Not bench-confirmed here** -
shares the SimpBMS decode with i3 but has not been run against Mini-E hardware
on this build.
