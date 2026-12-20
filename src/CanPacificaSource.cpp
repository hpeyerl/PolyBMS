// =============================================================================
// CanPacificaSource.cpp - Chrysler Pacifica BPCM acquisition (see header).
// =============================================================================
#include "CanPacificaSource.h"
#include <stdio.h>
#include "CANManager.h"
#include "bms_config.h"
#include "pool/ModulePool.h"

extern EEPROMSettings settings;

void CanPacificaSource::service()
{
    if (!pool_) return;

    for (int bus = 0; bus < MAX_CAN_BUSES; bus++) {
        if (settings.busVariant[bus] != CSC_VARIANT_PACIFICA)
            continue;

        for (int mod = 1; mod <= PAC_MAX_MODS; mod++) {
            PacSlaveData slave;
            if (!can_.getPacSlaveData(bus, mod, slave))
                continue;                     // never heard this module

            // Both temps arrive together once a 0x4A0/0x4A1 frame is seen; publish
            // only the sensors above the pack ignore threshold until then.
            float vt[PAC_TEMPS_PER_MOD];
            int   nt = 0;
            for (int sensor = 0; sensor < PAC_TEMPS_PER_MOD; sensor++)
                if (slave.temp[sensor] > -70.0f)
                    vt[nt++] = slave.temp[sensor];
            int numT = (nt > 0) ? nt : 1;

            int h = pool_->upsertModule((uint8_t)bus, (uint16_t)mod, PAC_CELLS_PER_MOD, (uint8_t)numT);
            if (h < 0)
                continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "PAC%d", mod);
            pool_->setSlaveLabel(h, lbl);

            for (int cell = 0; cell < PAC_CELLS_PER_MOD; cell++)
                pool_->setCell(h, (uint8_t)cell, slave.cellV[cell]);

            if (nt > 0)
                for (int sensor = 0; sensor < nt; sensor++)
                    pool_->setTemp(h, (uint8_t)sensor, vt[sensor]);
            else
                pool_->setTemp(h, 0, PAC_TEMP_INVALID);
            pool_->setFlags(h, 0);            // no BPCM fault register decoded
            pool_->setBalanceMask(h, 0);      // BPCM balances internally; no readback
            pool_->markSeen(h, slave.lastSeenMs);
        }
    }
}
