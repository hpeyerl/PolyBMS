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

    for (int bus = 0; bus < MAX_CAN_BUSES; bus++)
    for (int mod = 1; mod <= BMW_I3_MAX_MODS; mod++) {
        I3SlaveData slave;
        if (!can_.getI3SlaveData(bus, mod, slave))
            continue;                          // never received this slot

        int h = pool_->upsertModule((uint8_t)bus, (uint16_t)mod, BMW_I3_CELLS_PER_MOD, 2);
        if (h < 0)
            continue;

        // The i3 CSC id is (address - 1); the source owns this naming so the UI
        // can show "<bus>:CSCn" without any i3 knowledge of its own.
        char lbl[12];
        snprintf(lbl, sizeof(lbl), "CSC%d", mod - 1);
        pool_->setSlaveLabel(h, lbl);

        for (int cell = 0; cell < BMW_I3_CELLS_PER_MOD; cell++)
            pool_->setCell(h, (uint8_t)cell, slave.cellV[cell]);
        pool_->setTemp(h, 0, slave.temp[0]);
        pool_->setTemp(h, 1, slave.temp[1]);
        pool_->setFlags(h, 0);                    // i3 CSC has no fault register
        pool_->setBalanceMask(h, slave.balMask);  // per-cell bleeding flags (display)
        pool_->markSeen(h, slave.lastSeenMs);     // pool gates liveness on this
    }
}
