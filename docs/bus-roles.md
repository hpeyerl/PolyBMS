# Bus roles

A CAN bus in PolyBMS has two independent settings. Don't conflate them:

| Axis | Setting | Answers |
|---|---|---|
| **CSC variant** | `busVariant[b]` (per bus) | what cell-monitor dialect this bus decodes/polls |
| **Vehicle-bus role** | `vehicleBus` (one index) | which bus carries vehicle/charger-facing TX |

They are orthogonal. A bus can decode CSCs, be the vehicle bus, both, or
neither.

## CSC variant

Per-bus, set in the field. See [slaves/](slaves/README.md). `CSC_VARIANT_NONE`
means "decode no CSCs on this bus" - use it for a bus that only talks to the
vehicle/VCU.

## Vehicle bus

Exactly one bus is the vehicle bus (`settings.vehicleBus`, an index). On it
PolyBMS:

- sends the SimpBMS / Victron pack summary frames,
- runs the CANopen **SDO server** (`SdoServer`),
- emits the **charger heartbeat** (when CAN inhibit is enabled),
- watches for an external device to gate summary TX (bus-off safety).

Nothing CSC-related keys off `vehicleBus`; CSC decode keys off `busVariant[]`.

### Configuring it

- **Board default:** `kDefaultVehicleBus` in `board_config.h` (currently `0` on
  every board). Seeds NVS on factory reset; clamped to a valid bus on load.
- **Serial console:** `VEHICLE_BUS=N`.
- **Web UI:** the "Vehicle bus (SimpBMS/charger TX)" dropdown.

## Typical setups

- **Single-bus board (M5 Dial, T-CAN485):** bus 0 is both the vehicle bus and
  the CSC bus. `vehicleBus=0`, `busVariant[0]=<your CSC type>`.
- **Two-bus board (T-2CAN / -FD):** bus 0 = vehicle (`busVariant[0]=none`,
  `vehicleBus=0`), bus 1 = CSCs (`busVariant[1]=<CSC type>`). This keeps noisy
  CSC polling off the vehicle bus.

There is no rule forcing the split - the vehicle bus may also decode CSCs - but
the two-bus split above is the usual arrangement.
