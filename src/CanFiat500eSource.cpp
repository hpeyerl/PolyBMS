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

    for (int bus = 0; bus < MAX_CAN_BUSES; bus++) {
        if (settings.busVariant[bus] != CSC_VARIANT_FIAT500E)
            continue;

        for (int mod = 1; mod <= FIAT_MAX_MODS; mod++) {
            Fiat500eSlaveData slave;
            if (!can_.getFiat500eSlaveData(bus, mod, slave))
                continue;                      // never heard this module

            // Cells only: temps/balance not yet identified on the wire. Publish a
            // single INVALID temp so PackManager does not fall back to BMS_MAX_TEMPS
            // (setNumTemps(0) is a trap - it reads as "use the default count").
            int h = pool_->upsertModule((uint8_t)bus, (uint16_t)mod, (uint8_t)slave.numCells, 1);
            if (h < 0)
                continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "FIAT%d", mod);
            pool_->setSlaveLabel(h, lbl);

            for (int cell = 0; cell < slave.numCells; cell++)
                pool_->setCell(h, (uint8_t)cell, slave.cellV[cell]);
            pool_->setTemp(h, 0, FIAT_TEMP_INVALID);
            pool_->setFlags(h, 0);          // no fault register decoded yet
            pool_->setBalanceMask(h, 0);    // balance frames not yet identified
            pool_->markSeen(h, slave.lastSeenMs);
        }
    }
}
