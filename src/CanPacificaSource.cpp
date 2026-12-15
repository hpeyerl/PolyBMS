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

    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        if (settings.busVariant[b] != CSC_VARIANT_PACIFICA) continue;
        for (int a = 1; a <= PAC_MAX_MODS; a++) {
            PacSlaveData d;
            if (!can_.getPacSlaveData(b, a, d)) continue;   // never heard this module

            // Both temps arrive together once a 0x4A0/0x4A1 frame is seen; publish
            // only the sensors above the pack ignore threshold until then.
            float vt[PAC_TEMPS_PER_MOD];
            int   nt = 0;
            for (int t = 0; t < PAC_TEMPS_PER_MOD; t++)
                if (d.temp[t] > -70.0f) vt[nt++] = d.temp[t];
            int numT = (nt > 0) ? nt : 1;

            int h = pool_->upsertModule((uint8_t)b, (uint16_t)a, PAC_CELLS_PER_MOD, (uint8_t)numT);
            if (h < 0) continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "PAC%d", a);
            pool_->setSlaveLabel(h, lbl);

            for (int c = 0; c < PAC_CELLS_PER_MOD; c++) pool_->setCell(h, (uint8_t)c, d.cellV[c]);
            if (nt > 0) for (int t = 0; t < nt; t++) pool_->setTemp(h, (uint8_t)t, vt[t]);
            else        pool_->setTemp(h, 0, PAC_TEMP_INVALID);
            pool_->setFlags(h, 0);            // no BPCM fault register decoded
            pool_->setBalanceMask(h, 0);      // BPCM balances internally; no readback
            pool_->markSeen(h, d.lastSeenMs);
        }
    }
}
