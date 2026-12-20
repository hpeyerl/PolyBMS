// Host-sim stub for bms_config.h. Only the EEPROMSettings fields the LVGL UI
// reads - no NVS/secrets/Arduino. Shadows src/bms_config.h on the sim include path.
#pragma once
#include <stdint.h>

typedef struct {
    uint8_t  numCells;
    uint8_t  numSeries;
    uint8_t  numParallel;
    float    OverVSetpoint;
    float    UnderVSetpoint;
    float    balanceVoltage;
    float    balanceHyst;
    uint8_t  canInhibitEnabled;
    uint32_t chargerHeartbeatID;
    float    IgnoreTempThresh;
} EEPROMSettings;
