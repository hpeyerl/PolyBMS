# Fiat 500e (1st gen) CSC

`CSC_VARIANT_FIAT500E` (5). The 500e's internal cell-supervision bus, spoken
over UDS/ISO-TP. **Scaffold - cells only, unconfirmed on hardware.**

- **Transport:** CAN, 500 kbit/s, standard 11-bit IDs.
- **Geometry:** 9 CSC modules, cells per module `{12,10,10,10,10,10,11,12,12}` =
  97 total. Module `m = (id - 0x11) / 2`.
- **Framing:** UDS/ISO-TP per module ID (`0x11,0x13,..,0x21`, odd). First frame
  `type 1` (length = `((d[0]&0x0F)<<8)|d[1]`, payload `d[2..7]`); consecutive
  `type 2` (seq = `d[0]&0x0F`, `d[1..7]`). Reassemble to the stated length.
- **Cells:** a completed message with signature `0x71 0x07` carries cells from
  **byte 13**, each **14-bit big-endian**, `mV = raw*0.38149 + 18.2`
  (PROVISIONAL scaling - retune per build).

## Two CAN buses

The 500e pack exposes two buses. PolyBMS uses only the first:

- **Internal CSC bus** (this variant): per-cell data as above.
- **External / EVCU bus:** extended IDs `0xNNNNA046` (e.g. `0x0258A046` = pack
  V/I), **pack-level only** - the stock BMS reporting to the vehicle. PolyBMS
  replaces that BMS, so it decodes nothing here and needs no second-bus config.
  Wire the CSC bus to a PolyBMS bus and set that bus's variant to Fiat 500e.

## Caveats / open work (for Peterson)

This is a starting point, not a finished driver:

- **Temperature bytes are NOT identified.** The analysed capture was ~34 s - too
  short for a real cell/pack temperature to move - so no byte could be confirmed
  as temperature. Needs a capture of **minutes across a real temp change**. No
  temps are published yet.
- **Balance is NOT identified.** Need a capture taken **while balancing is
  actively commanded** to find the balance-command frames.
- **Poll/request not implemented.** The UDS requests are known from the capture
  (even IDs `0x10-0x20`: `10 01` then RoutineControl `31 10 3C..` / `31 11 C0`),
  so a BPCM-less pack is drivable, but PolyBMS currently only **listens** (RX) to
  an intact pack's own polling. Add a poller to drive a standalone pack.
- **Scaling is provisional** - `FIAT_CELL_SCALE` / `FIAT_CELL_OFFSET` in
  `bms_config.h` were fitted from the capture; bench-check and retune.

## Wiring

CSC bus CAN pair to a PolyBMS bus; set that bus to Fiat 500e. RX is enough while
listening to an intact pack. No special GPIO.

## Provenance

Clean reimplementation from the wire protocol Peterson (github **peperast**,
`Fiat500E_BMS_reverseEng`) reverse-engineered - not a copy of his sketch.
Decoders in `Fiat500eProtocol.h`. License: his repo is currently all-rights-
reserved; use pending a grant. **Untested here.**
