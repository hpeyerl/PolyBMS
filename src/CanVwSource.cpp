// =============================================================================
// CanVwSource.cpp - VW CMU CAN acquisition (see CanVwSource.h).
// =============================================================================
#include "CanVwSource.h"
#include <stdio.h>
#include "CANManager.h"
#include "bms_config.h"
#include "pool/ModulePool.h"

extern EEPROMSettings settings;

void CanVwSource::service()
{
    if (!pool_) return;

    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        if (settings.busVariant[b] != CSC_VARIANT_VW_MEB) continue;
        for (int a = 1; a <= VW_MAX_MODS; a++) {
            VwSlaveData d;
            if (!can_.getVwSlaveData(b, a, d)) continue;   // never heard this module

            int nc = (d.numCells > 0 && d.numCells <= VW_CELLS_PER_MOD)
                         ? d.numCells : VW_CELLS_PER_MOD;

            // Compact only the sensors above the pack's ignore threshold; VW
            // modules report 1-3 temps and mark absent ones VW_TEMP_INVALID.
            float vt[VW_TEMPS_PER_MOD];
            int   nt = 0;
            for (int t = 0; t < VW_TEMPS_PER_MOD; t++)
                if (d.temp[t] > -70.0f) vt[nt++] = d.temp[t];
            int numT = (nt > 0) ? nt : 1;   // never 0 (setNumTemps(0) -> MAX)

            int h = pool_->upsertModule((uint8_t)b, (uint16_t)a, (uint8_t)nc, (uint8_t)numT);
            if (h < 0) continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "VW%d", a);
            pool_->setSlaveLabel(h, lbl);

            for (int c = 0; c < nc; c++) pool_->setCell(h, (uint8_t)c, d.cellV[c]);
            if (nt > 0) for (int t = 0; t < nt; t++) pool_->setTemp(h, (uint8_t)t, vt[t]);
            else        pool_->setTemp(h, 0, VW_TEMP_INVALID);   // excluded by pack filter
            pool_->setFlags(h, 0);               // no VW module fault register decoded
            pool_->setBalanceMask(h, d.balMask); // per-cell bleed flags (display)
            pool_->markSeen(h, d.lastSeenMs);    // pool gates liveness on this
        }
    }
}
