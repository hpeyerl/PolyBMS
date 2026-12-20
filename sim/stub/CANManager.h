// Host-sim stub for CANManager.h. The LVGL UI only calls getChargerActive();
// the real header pulls FreeRTOS + CAN backends we don't build on host.
#pragma once

class CANManager {
public:
    bool getChargerActive() const { return chargerActive_; }
    bool chargerActive_ = true;
};
