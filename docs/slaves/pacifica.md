# Chrysler Pacifica BPCM

`CSC_VARIANT_PACIFICA` (4). The Pacifica PHEV Battery Pack Control Module is the
pack's own BMS. **RX-only, untested.**

- **Transport:** CAN, 500 kbit/s, standard IDs.
- **Geometry:** 6 modules, 16 cells/module, 2 temps/module.
- **No polling:** once woken, the BPCM broadcasts on its own and balances
  internally. polybms only listens.
- **Cells:** 0x487 + 4*(m-1) + sub, module m 1..6, sub 0..3, 4 cells each
  (16-bit big-endian mV).
- **Temps:** 0x4A0 (modules 1-3) / 0x4A1 (modules 4-6), 2 per module, byte - 40.
- **Other:** 0x307 coolant outlet/inlet (byte - 40); 0x150 HVIL status + an
  11-bit field (pack V or SOC - unresolved).

## Caveats

- **Wake pulse required.** The BPCM stays asleep until it sees **12 V on
  connector pin 9**. polybms pulses it at boot via `PIN_PAC_WAKE` driving an
  EXTERNAL high-side switch (it is NOT 12 V off a GPIO).
  - `PIN_PAC_WAKE` defaults to **-1 (no wake GPIO)**; set it in board build
    flags for a Pacifica build or the pack never wakes.
  - `PAC_WAKE_ACTIVE` = HIGH, `PAC_WAKE_PULSE_MS` = 200 (pulse length
    unconfirmed).
- **No balancing commands** - the BPCM balances itself; nothing to send.
- Frame map is from one 2023 pack's bench DBC; **unconfirmed on other pack
  years** and unconfirmed on hardware here.

## Wiring

- CAN pair to the BPCM on the assigned bus (RX is enough; the bus need not TX).
- Wake line: `PIN_PAC_WAKE` GPIO -> high-side switch -> 12 V -> BPCM pin 9.

## Provenance

Decode from Slyd's bench DBC (diyelectriccar.com thread 211649) via
robertwa1974/M5Dial-BMS. Decoders in `PacificaProtocol.h`. **Untested.**
