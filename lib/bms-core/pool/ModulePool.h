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
    virtual void markSeen(int handle)                           = 0; // liveness
    virtual void setFlags(int handle, uint32_t flags)           = 0; // balancing/fault bits
};
