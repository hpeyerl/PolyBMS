#pragma once
// =============================================================================
// GvretServer - GVRET network server for SavvyCAN (ESP32RET-compatible).
//
//   - UDP announce: broadcast to :17222 so SavvyCAN auto-discovers us. SavvyCAN
//     only listens and records the sender IP; it never probes first and ignores
//     the payload (we send an ident string anyway).
//   - TCP :23: the GVRET binary command/frame stream. SavvyCAN opens the link,
//     sends E7 E7 then F1-framed commands (num-buses / canbus-params / dev-info /
//     time-sync / comm-validation) and REQUIRES matching replies - notably it
//     pings F1 09 periodically and drops us after ~5 s if we don't echo it.
//   - Multi-bus: pushFrame() tags each frame with its CAN bus, which SavvyCAN
//     reads from the high nibble of the length byte, so CAN0/CAN1 stay separate.
//
// Protocol confirmed against SavvyCAN 220-1 source (connectionwindow.cpp UDP
// discovery; gvretserial.cpp TCP handshake + BUILD_CAN_FRAME). robertwa1974/
// M5Dial-BMS has a single-bus TCP stub (no UDP, no handshake); this is a fuller
// implementation so the link actually stays up.
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

class GvretServer {
public:
    void begin();
    void loop();                 // service from WiFiManager::loop() while WiFi up
    void stop();

    // Called from wifiLogCAN() for every RX/TX frame on any bus. May run on the
    // CAN RX task (core 0); it only enqueues into a lock-guarded ring. The TCP
    // socket is written solely from loop() (one task), so there is no cross-task
    // socket access.
    void pushFrame(uint8_t bus, uint32_t id, const uint8_t *data, uint8_t len,
                   bool extended);

private:
    WiFiServer tcp_{23};
    WiFiClient client_;
    WiFiUDP    udp_;
    bool       running_   = false;
    bool       connected_ = false;
    uint32_t   lastAnnounceMs_ = 0;

    // Frame hand-off ring: multiple producers (CAN RX task + TX paths) enqueue
    // under mux_; loop() is the single consumer that drains and writes the socket.
    struct GFrame { uint32_t id; uint32_t ts; uint8_t data[8]; uint8_t len; uint8_t bus; uint8_t ext; };
    static const int RING = 64;
    GFrame   ring_[RING];
    volatile int rHead_ = 0;
    volatile int rTail_ = 0;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    void drainRing();
    void writeFrame(const GFrame &f);

    // Inbound command parser (byte-at-a-time; GVRET commands are F1 <cmd> [args]).
    enum RxState { RX_IDLE, RX_CMD, RX_SKIP, RX_FRAME_HDR, RX_FRAME_DATA };
    RxState rxState_ = RX_IDLE;
    int     rxSkip_  = 0;         // bytes left to discard for the current command
    bool    rxFrameFd_ = false;   // current inbound BUILD_CAN_FRAME is the FD variant
    uint8_t rxHdr_[8];
    int     rxHdrPos_ = 0;

    void announce();
    void serviceClient();
    void handleByte(uint8_t b);
    void dispatch(uint8_t cmd);
    void send(const uint8_t *buf, int n);
};
