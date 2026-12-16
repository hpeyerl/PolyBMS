// =============================================================================
// CanFiat500eSource.cpp - Fiat 500e internal CSC bus acquisition (see header).
// =============================================================================
#include "CanFiat500eSource.h"
#include <stdio.h>
#include "CANManager.h"
#include "bms_config.h"
#include "pool/ModulePool.h"

extern EEPROMSettings settings;

void CanFiat500eSource::service()
{
    if (!pool_) return;

    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        if (settings.busVariant[b] != CSC_VARIANT_FIAT500E) continue;
        for (int m = 1; m <= FIAT_MAX_MODS; m++) {
            Fiat500eSlaveData d;
            if (!can_.getFiat500eSlaveData(b, m, d)) continue;   // never heard this module

            // Cells only: temps/balance not yet identified on the wire. Publish a
            // single INVALID temp so PackManager does not fall back to BMS_MAX_TEMPS
            // (setNumTemps(0) is a trap - it reads as "use the default count").
            int h = pool_->upsertModule((uint8_t)b, (uint16_t)m, (uint8_t)d.numCells, 1);
            if (h < 0) continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "FIAT%d", m);
            pool_->setSlaveLabel(h, lbl);

            for (int c = 0; c < d.numCells; c++) pool_->setCell(h, (uint8_t)c, d.cellV[c]);
            pool_->setTemp(h, 0, FIAT_TEMP_INVALID);
            pool_->setFlags(h, 0);          // no fault register decoded yet
            pool_->setBalanceMask(h, 0);    // balance frames not yet identified
            pool_->markSeen(h, d.lastSeenMs);
        }
    }
}
