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

    for (int bus = 0; bus < MAX_CAN_BUSES; bus++) {
        if (settings.busVariant[bus] != CSC_VARIANT_VW_MEB)
            continue;

        for (int mod = 1; mod <= VW_MAX_MODS; mod++) {
            VwSlaveData slave;
            if (!can_.getVwSlaveData(bus, mod, slave))
                continue;                      // never heard this module

            int nc = (slave.numCells > 0 && slave.numCells <= VW_CELLS_PER_MOD)
                         ? slave.numCells : VW_CELLS_PER_MOD;

            // Compact only the sensors above the pack's ignore threshold; VW
            // modules report 1-3 temps and mark absent ones VW_TEMP_INVALID.
            float vt[VW_TEMPS_PER_MOD];
            int   nt = 0;
            for (int sensor = 0; sensor < VW_TEMPS_PER_MOD; sensor++)
                if (slave.temp[sensor] > -70.0f)
                    vt[nt++] = slave.temp[sensor];
            int numT = (nt > 0) ? nt : 1;   // never 0 (setNumTemps(0) -> MAX)

            int h = pool_->upsertModule((uint8_t)bus, (uint16_t)mod, (uint8_t)nc, (uint8_t)numT);
            if (h < 0)
                continue;

            char lbl[12];
            snprintf(lbl, sizeof(lbl), "VW%d", mod);
            pool_->setSlaveLabel(h, lbl);

            for (int cell = 0; cell < nc; cell++)
                pool_->setCell(h, (uint8_t)cell, slave.cellV[cell]);

            if (nt > 0)
                for (int sensor = 0; sensor < nt; sensor++)
                    pool_->setTemp(h, (uint8_t)sensor, vt[sensor]);
            else
                pool_->setTemp(h, 0, VW_TEMP_INVALID);   // excluded by pack filter
            pool_->setFlags(h, 0);                  // no VW module fault register decoded
            pool_->setBalanceMask(h, slave.balMask); // per-cell bleed flags (display)
            pool_->markSeen(h, slave.lastSeenMs);    // pool gates liveness on this
        }
    }
}
