# Credits & etymology

PolyBMS is a merge of two forks that both descend from the TeslaBMS/SimpBMS
lineage. This file records where things actually came from - kept honest because
an unverified protocol once propagated repo-to-repo under a plausible-but-wrong
citation (see the note at the end).

## Upstream lineage

- **collin80 / TeslaBMS** - https://github.com/collin80/TeslaBMS
  Original BMS architecture (module model, pack manager) and Tesla module support.
- **Tom-evnut / SimpBMS, BMWPhevBMS** - https://github.com/Tom-evnut/SimpBMS
  SimpBMS architecture; BMW CSC CAN protocol research (polled 0x080 / 0x100-0x17F);
  the BMS->charger/inverter summary frame set and wiring/pinout references.
- **ronaegis / tesla-bms-esp32s3** - https://github.com/ronaegis/tesla-bms-esp32s3
  ESP32 TWAI (native CAN) port pattern.

## Protocols

- **Victron / SMA "BMS-CAN" summary frames** - the TX frames `0x351` (limits),
  `0x355` (SoC/SoH), `0x356` (V/I/T), `0x35A` (alarms), `0x35E`/`0x35F` (identity),
  plus the Zombieverter-extended `0x373`, follow the Victron VE.Can BMS protocol as
  implemented by SimpBMS. Consumed by Victron GX devices, inverters, chargers.
- **BMW i3 CSC (0x1xx / "BMWI3" variant)** - reverse-engineered by **hpeyerl** from
  Vicinity Motor Corp pack SME CAN captures; confirmed byte-for-byte against a real
  SME (poll on 0x080, cells on 0x12n-0x15n). Code generated with Claude under
  hpeyerl's steering/review.
- **Tesla modules** - BQ76PL536A serial protocol from collin80/TeslaBMS via
  Tom-evnut/TeslaBMSV2 (M5Dial's cell-scaling constant matches TeslaBMSV2 exactly).
- **BMW PHEV CSC** (SP06/SP41/SP44, 0x120-0x18F) - NOT from SimpBMS; reverse-engineered
  on the openinverter forum (user **mane2**, "BMW BMS modules" thread, June 2025,
  hardware-confirmed), carried via M5Dial-BMS.
- **Mini-E / Chrysler CSC** - via robertwa1974 / M5Dial-BMS (below); provenance TBD.

## Merged forks

- **hpeyerl / bmw-i3-bms-tcan485** - multi-bus CAN acquisition (`ICanBackend` with
  TWAI / MCP2515 / MCP2518FD), per-bus slave variant, compile-time board table,
  CANopen SDO server for the evj55 dashboard.
- **robertwa1974 / M5Dial-BMS** (and hpeyerl's fork) - Tesla / BMW PHEV / Chrysler
  slave drivers, the LVGL M5Dial UI, and the CMU-type selection model.

## Provenance note (why this file is careful)

A `0x3D1-0x3D8` "native BMW i3" cell-read scheme was inherited through
robertwa1974/M5Dial-BMS, cited to a repo that contained no such code. It matched
no real i3 CSC and never worked on hardware; it was removed. **Every slave-protocol
driver here must carry its provenance: hardware-confirmed vs unverified, and the
source.** Plausible-looking is not the same as confirmed.

## License

MIT, consistent with the upstream lineage.
