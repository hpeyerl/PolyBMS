#pragma once
// =============================================================================
// WiFiManager.h - BMW i3 / T-CAN485 stripped WiFi AP + JSON status
// =============================================================================
#include <Arduino.h>

class WiFiManager {
public:
    WiFiManager();
    bool   begin();
    void   end();
    bool   isRunning() const;
    String getIP()     const;
    void   loop();      // placeholder, async server needs no polling

private:
    bool   running;
    String ipAddr;
};

// Called by CANManager RX/TX to log frames to the rolling CAN buffer and feed
// the GVRET/SavvyCAN stream. `bus` is the CAN bus index the frame belongs to.
void wifiLogCAN(uint8_t bus, uint32_t id, uint8_t *data, uint8_t len);
