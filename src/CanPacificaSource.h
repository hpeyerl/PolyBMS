#pragma once
// =============================================================================
// CanPacificaSource - Chrysler Pacifica PHEV BPCM acquisition source.
//
// Reads CANManager's PacSlaveData staging buffers for every (bus, module) on a
// bus set to CSC_VARIANT_PACIFICA and publishes into a ModulePool. Knows the
// Pacifica shape (16 cells / 2 temps per module); the pool/pack stay generic.
// sourceId = bus index, localIndex = module number. RX-only (the BPCM balances
// internally - no commands).
//
// Provenance: decoders are robertwa1974/M5Dial-BMS's PacificaProtocol.h, built
// from Slyd's public bench DBC. UNCONFIRMED on hardware here.
// =============================================================================
#include "source/ModuleSource.h"
#include "pool/ModulePool.h"
#include "bms_config.h"   // MAX_CAN_BUSES

class CANManager;

class CanPacificaSource : public ModuleSource {
public:
    explicit CanPacificaSource(CANManager &can) : can_(can) {}

    bool        begin(ModulePool &pool) override { pool_ = &pool; return true; }
    void        service()               override;
    const char *name() const            override { return "Pacifica BPCM CAN"; }
    uint8_t     id() const              override { return 0; }  // per-bus sourceId used directly

private:
    CANManager &can_;
    ModulePool *pool_ = nullptr;
};
