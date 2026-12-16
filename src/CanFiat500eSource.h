#pragma once
// =============================================================================
// CanFiat500eSource - Fiat 500e (1st gen) internal CSC bus acquisition source.
//
// Reads CANManager's Fiat500eSlaveData staging for every (bus, module) on a bus
// set to CSC_VARIANT_FIAT500E and publishes into a ModulePool. Knows the 500e
// shape (variable cells per CSC, 9 CSCs); the pool/pack stay generic.
// sourceId = bus index, localIndex = module number (1-based). RX-only for now.
//
// SCAFFOLD: cells only. Temperature and balance are not yet identified on the
// wire (see Fiat500eProtocol.h TODOs), so no temps/balance are published.
//
// Provenance: decoders are Fiat500eProtocol.h, a clean reimplementation from the
// wire protocol Peterson (github peperast) reverse-engineered. UNCONFIRMED here.
// =============================================================================
#include "source/ModuleSource.h"
#include "pool/ModulePool.h"
#include "bms_config.h"   // MAX_CAN_BUSES

class CANManager;

class CanFiat500eSource : public ModuleSource {
public:
    explicit CanFiat500eSource(CANManager &can) : can_(can) {}

    bool        begin(ModulePool &pool) override { pool_ = &pool; return true; }
    void        service()               override;
    const char *name() const            override { return "Fiat 500e CSC CAN"; }
    uint8_t     id() const              override { return 0; }  // per-bus sourceId used directly

private:
    CANManager &can_;
    ModulePool *pool_ = nullptr;
};
