// =============================================================================
// CanI3Source.cpp - BMW i3 CAN acquisition (see CanI3Source.h).
// =============================================================================
#include "CanI3Source.h"
#include <stdio.h>
#include "CANManager.h"
#include "bms_config.h"
#include "pool/ModulePool.h"

void CanI3Source::service()
{
    if (!pool_) return;

    for (int b = 0; b < MAX_CAN_BUSES; b++)
    for (int a = 1; a <= BMW_I3_MAX_MODS; a++) {
        I3SlaveData d;
        if (!can_.getI3SlaveData(b, a, d)) continue;   // never received this slot

        int h = pool_->upsertModule((uint8_t)b, (uint16_t)a, BMW_I3_CELLS_PER_MOD, 2);
        if (h < 0) continue;

        // The i3 CSC id is (address - 1); the source owns this naming so the UI
        // can show "<bus>:CSCn" without any i3 knowledge of its own.
        char lbl[12];
        snprintf(lbl, sizeof(lbl), "CSC%d", a - 1);
        pool_->setSlaveLabel(h, lbl);

        for (int c = 0; c < BMW_I3_CELLS_PER_MOD; c++)
            pool_->setCell(h, (uint8_t)c, d.cellV[c]);
        pool_->setTemp(h, 0, d.temp[0]);
        pool_->setTemp(h, 1, d.temp[1]);
        pool_->setFlags(h, 0);                 // i3 CSC has no fault register
        pool_->setBalanceMask(h, d.balMask);   // per-cell bleeding flags (display)
        pool_->markSeen(h, d.lastSeenMs);      // pool gates liveness on this
    }
}
