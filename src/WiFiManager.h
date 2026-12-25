#pragma once
// =============================================================================
// WiFiManager.h - WiFi (STA/AP) + JSON status web UI, OTA, and GVRET server.
//
// STA mode is non-blocking and self-healing: begin() kicks off the connect and
// returns immediately (so CAN and pack protection are never held up), then
// loop() supervises - it keeps retrying forever, brings the web/OTA/GVRET
// services up once an IP arrives (however late), and reconnects after a drop
// (e.g. the truck AP sleeping and waking). If STA never connects, a rescue AP
// with a DISTINCT name (AP_SSID, never the STA SSID) comes up so the device
// stays reachable for reconfiguration while STA keeps trying underneath.
// =============================================================================
#include <Arduino.h>

class WiFiManager {
public:
    WiFiManager();
    bool   begin();
    void   end();
    bool   isRunning() const;
    String getIP()     const;
    void   loop();      // STA supervisor + OTA/GVRET service

private:
    // Bring up the web server, OTA and GVRET. Called once an interface has an
    // IP: immediately for AP mode, on first STA connect otherwise.
    void   startNetServices();
    // STA state machine: connect/reconnect, deferred service bring-up, rescue AP.
    void   superviseSta();

    bool     running;         // manager active (loop() should be serviced)
    bool     servicesUp_;     // web/OTA/GVRET started (needs an IP)
    bool     everConnected_;  // STA has connected at least once since begin()
    bool     rescueApUp_;     // distinct-named rescue AP is currently up
    uint32_t staStartMs_;     // when the current STA attempt window started
    uint32_t lastRetryMs_;    // last explicit reconnect kick
    String   ipAddr;
};

// Called by CANManager RX/TX to log frames to the rolling CAN buffer and feed
// the GVRET/SavvyCAN stream. `bus` is the CAN bus index the frame belongs to.
void wifiLogCAN(uint8_t bus, uint32_t id, uint8_t *data, uint8_t len);
