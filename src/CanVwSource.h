#pragma once
// =============================================================================
// CanVwSource - VW CMU (MEB / MQB) CAN acquisition source (ModuleSource).
//
// Reads CANManager's VwSlaveData staging buffers for every (bus, module) on a
// bus set to CSC_VARIANT_VW_MEB and publishes the readings into a ModulePool. Knows
// the VW shape (up to 13 cells / 3 temps, per-module cell count); the pool and
// pack aggregation stay generic. sourceId = bus index, localIndex = module
// number. The pool owns the staleness window (markSeen carries lastSeenMs).
//
// Provenance: decoders ported from Tom de Bree's VWBMSV2 (MIT, Simp ECO
// Engineering (c)2019) via robertwa1974/M5Dial-BMS. UNCONFIRMED on hardware here.
// =============================================================================
#include "source/ModuleSource.h"
#include "pool/ModulePool.h"
#include "bms_config.h"   // MAX_CAN_BUSES

class CANManager;

class CanVwSource : public ModuleSource {
public:
    explicit CanVwSource(CANManager &can) : can_(can) {}

    bool        begin(ModulePool &pool) override { pool_ = &pool; return true; }
    void        service()               override;
    const char *name() const            override { return "VW CMU CAN"; }
    uint8_t     id() const              override { return 0; }  // per-bus sourceId used directly

private:
    CANManager &can_;
    ModulePool *pool_ = nullptr;
};
