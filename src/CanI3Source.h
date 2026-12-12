#pragma once
// =============================================================================
// CanI3Source - BMW i3 CAN acquisition source (ModuleSource).
//
// Reads CANManager's I3SlaveData staging buffers for every (bus, address) and
// publishes the readings into a ModulePool. This is the one piece that knows the
// i3 CSC shape (12 cells / 2 temps); the pool and pack aggregation stay generic.
// One source covers all i3 CAN buses: sourceId = bus index, localIndex = module
// address. The pool owns the staleness window (markSeen carries lastSeenMs).
//
// Provenance: hardware-confirmed against real BMW i3 CSC traffic (0x1xx dialect).
// =============================================================================
#include "source/ModuleSource.h"
#include "pool/ModulePool.h"
#include "bms_config.h"   // MAX_CAN_BUSES

class CANManager;

class CanI3Source : public ModuleSource {
public:
    explicit CanI3Source(CANManager &can) : can_(can) {}

    bool        begin(ModulePool &pool) override {
        pool_ = &pool;
        // sourceId == CAN bus index; label each bus so UIs can tag a module by the
        // CAN interface it arrived on without hardcoding the transport elsewhere.
        static const char *const kCanLabels[] =
            { "CAN0", "CAN1", "CAN2", "CAN3", "CAN4", "CAN5", "CAN6", "CAN7" };
        for (int b = 0; b < MAX_CAN_BUSES && b < 8; b++)
            pool.setSourceLabel((uint8_t)b, kCanLabels[b]);
        return true;
    }
    void        service()               override;
    const char *name() const            override { return "BMW i3 CAN"; }
    uint8_t     id() const              override { return 0; }  // per-bus sourceId used directly

private:
    CANManager &can_;
    ModulePool *pool_ = nullptr;
};
