#pragma once
#include <stdint.h>
// =============================================================================
// ModuleSource - an acquisition source: one transport bound to one slave
// protocol. Examples:
//   - a CAN bus running the i3 dialect        (CanModuleSource + i3 CanSlaveProtocol)
//   - a Tesla BQ76PL536 UART daisy-chain      (TeslaSerialModuleSource)
// Multiple sources coexist on different transports and all fill ONE ModulePool,
// so a single pack can mix CAN and serial slaves.
// =============================================================================
class ModulePool;

class ModuleSource {
public:
    virtual ~ModuleSource() {}

    virtual bool        begin(ModulePool &pool) = 0; // bring up transport, bind pool
    virtual void        service()               = 0; // called from main loop / RX task
    virtual const char *name() const            = 0; // for logs / UI
    virtual uint8_t     id() const              = 0; // sourceId stamped into the pool
};
