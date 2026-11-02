#pragma once
#include <stdint.h>
#include "../can/ICanBackend.h"   // CanFrame
// =============================================================================
// CanSlaveProtocol - a CAN "dialect" decoder (BMW i3, Mini-E, PHEV, Chrysler).
// Pure protocol, independent of which controller moves the bytes: given RX
// frames it publishes module readings into the pool, and (for polled dialects)
// emits the next command frame. A CanModuleSource = { ICanBackend, CanSlaveProtocol }.
//
// hardwareConfirmed() enforces provenance discipline: a dialect that has NOT
// been verified against real hardware says so, so a fabricated scheme (cf. the
// removed 0x3D1-0x3D8 "native i3", see CREDITS.md) cannot masquerade as real.
// =============================================================================
class ModulePool;

class CanSlaveProtocol {
public:
    virtual ~CanSlaveProtocol() {}

    virtual const char *name() const            = 0;
    virtual bool        hardwareConfirmed() const = 0;  // provenance

    // Decode one RX frame into the pool (sourceId = the owning bus). Returns
    // true if the frame belonged to this dialect.
    virtual bool onFrame(const CanFrame &f, uint8_t sourceId, ModulePool &pool) = 0;

    // Fill `out` with the next periodic poll/command frame, if this dialect is
    // polled (i3 / Mini-E / PHEV send 0x080...). Returns false if nothing to send.
    virtual bool nextPoll(CanFrame &out) = 0;
};
