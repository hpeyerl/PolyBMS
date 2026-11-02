# PolyBMS core interfaces (S2 proposal)

Three small interfaces in `lib/bms-core/` let heterogeneous slaves, transports,
and UIs share one brain. This is the merge contract - the piece worth Rob's eyes.

```
   ModuleSource (acquisition)                 ModulePool (shared state)
   ---------------------------                -------------------------
   CanModuleSource  ----\                     upsertModule(src,idx,nCells,nTemps)
     ICanBackend  (TWAI/MCP2515/MCP2518FD)     setCell / setTemp / markSeen / setFlags
     CanSlaveProtocol (i3 / mini-e / phev /     ^   ^
                       chrysler)               |   |
   TeslaSerialModuleSource  -------------------+   |
     (BQ76PL536 UART)                              |
                                                   |
   BMSModuleManager  <--- implements ModulePool ---+   (aggregation, SoC, faults,
                                                        telemetry, SDO) -> UIs read
```

## How existing code maps

| Interface | Our code (bmw-i3) | Rob's code (M5Dial-BMS) |
|-----------|-------------------|--------------------------|
| `ICanBackend` | TWAI / MCP2515 / MCP2518FD (done) | n/a (single CAN) |
| `CanSlaveProtocol` | i3 (0x080 poll), Mini-E | PHEV, Chrysler |
| `ModuleSource` | `CanModuleSource` wraps backend+protocol | `TeslaSerialModuleSource` (UART) |
| `ModulePool` | `BMSModuleManager` becomes the pool impl | same |

## Why these shapes

- **Variable geometry** lives in `upsertModule(nCells, nTemps)` - no global 12/2.
- **Transport vs dialect split**: a CAN source is `{backend, protocol}`, so an i3
  pack on an MCP2518FD and an i3 pack on native TWAI reuse the same `CanSlaveProtocol`.
- **Tesla is just another `ModuleSource`** - serial, no `CanSlaveProtocol`, fills the
  same pool, so a pack can mix Tesla + CAN modules (monitoring; balancing/charging of
  a mixed pack is deliberate per-module-capability logic, not free).
- **`hardwareConfirmed()`** on each dialect bakes in provenance (see CREDITS.md).

## Next (S2b / S3)

- Make `BMSModule` carry `numTemps` + size arrays to the max; `BMSModuleManager`
  implement `ModulePool`.
- Wrap today's `CANManager` as a `CanModuleSource`; extract i3/Mini-E decode into
  `CanSlaveProtocol` impls.
- Port a Tesla (UART) and a PHEV (CAN) driver from M5Dial-BMS behind these.
