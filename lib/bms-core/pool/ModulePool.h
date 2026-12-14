#pragma once
#include <stdint.h>
// =============================================================================
// ModulePool - the WRITE side of the shared module pool.
//
// Acquisition sources publish cell/temp readings here; the pack manager and UIs
// read aggregated results separately. Module GEOMETRY is per-module, not global
// (i3 = 12 cells / 2 temps, PHEV = 16 / 4, Tesla = 6 / 2), so a source declares
// each module's shape the first time it appears. A module's stable identity is
// (sourceId, localIndex); upsertModule returns an opaque handle for fast writes.
//
// This is what lets heterogeneous modules from heterogeneous sources (CAN
// dialects + Tesla serial) coexist in one pack.
// =============================================================================
class ModulePool {
public:
    virtual ~ModulePool() {}

    // Register or refresh a module's geometry. Returns a handle (>=0) or -1 if
    // the pool is full. Idempotent for a given (sourceId, localIndex).
    virtual int  upsertModule(uint8_t sourceId, uint16_t localIndex,
                              uint8_t numCells, uint8_t numTemps) = 0;

    virtual void setCell(int handle, uint8_t cell, float volts) = 0;
    virtual void setTemp(int handle, uint8_t idx,  float degC)  = 0;
    // Liveness: lastSeenMs is the slave's actual last-contact time (millis()
    // timebase). The pool owns the single staleness window; passing mark-time
    // instead would stack a second window on top of the source's own.
    virtual void markSeen(int handle, uint32_t lastSeenMs)      = 0;
    virtual void setFlags(int handle, uint32_t flags)           = 0; // balancing/fault bits

    // Advertise a human label for a sourceId (e.g. "CAN0", "UART0", "Tesla chain")
    // so UIs/logs can tag a module by its source without hardcoding a transport.
    // The label must have static storage (a string literal). Default: ignored.
    virtual void setSourceLabel(uint8_t /*sourceId*/, const char * /*label*/) {}

    // Per-slave label the source gives one module (e.g. "CSC5", "S3"). Lets the UI
    // show "<sourceLabel>:<slave>" with the source owning its own dialect naming.
    virtual void setSlaveLabel(int /*handle*/, const char * /*label*/) {}

    // Per-cell balancing bitmask for display (sources that have balance telemetry).
    // Default no-op so sources without it need no change.
    virtual void setBalanceMask(int /*handle*/, uint16_t /*mask*/) {}
};
