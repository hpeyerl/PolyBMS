#pragma once
// =============================================================================
// TeslaSerialSource - Tesla / BQ76PL536A CMU acquisition over a UART daisy-chain
// (ModuleSource). One source owns one UART and publishes every addressed module
// into the shared ModulePool, so Tesla modules coexist with CAN (i3) slaves in
// a single pack - the mixed-source balancing story in REVIEW_NOTES.
//
// sourceId is distinct from the CAN bus ids CanI3Source uses (0..MAX_CAN_BUSES-1),
// so pool keys (sourceId, localIndex) never collide. localIndex = CMU address.
//
// Protocol ported from robertwa1974/M5Dial-BMS (TeslaBMS lineage):
//   framing      <- BMSUtil (CRC-8/0x07, addr<<1 | write-bit, retry/reply)
//   per-module   <- BMSModule::readModuleValues (ADC scale + Steinhart-Hart)
//   enumeration  <- BMSModuleManager renumber/setupBoards/findBoards + wake
// =============================================================================
#include <Arduino.h>
#include "source/ModuleSource.h"
#include "pool/ModulePool.h"

#ifndef TESLA_MAX_MODULES
#define TESLA_MAX_MODULES   20    // BQ76PL536A address space used (1..MAX)
#endif
#define TESLA_CELLS_PER_MOD  6
#define TESLA_TEMPS_PER_MOD  2

class HardwareSerial;

class TeslaSerialSource : public ModuleSource {
public:
    // uartNum: ESP32 UART peripheral (1 or 2). rx/tx: GPIOs. baud: 612500 for
    // the Tesla CMU chain. sourceId: pool source key (keep clear of CAN bus ids).
    TeslaSerialSource(uint8_t uartNum, int rxPin, int txPin,
                      uint32_t baud, uint8_t sourceId)
        : uartNum_(uartNum), rxPin_(rxPin), txPin_(txPin),
          baud_(baud), sourceId_(sourceId) {}

    bool        begin(ModulePool &pool) override;
    void        service()               override;
    const char *name() const            override { return "Tesla UART"; }
    uint8_t     id() const              override { return sourceId_; }

    // Re-run enumeration (broadcast reset + address assign + find). Safe to call
    // from a console command; blocks briefly on serial round-trips.
    void        reenumerate();

private:
    uint8_t  uartNum_;
    int      rxPin_, txPin_;
    uint32_t baud_;
    uint8_t  sourceId_;

    ModulePool    *pool_   = nullptr;
    HardwareSerial *serial_ = nullptr;

    bool exists_[TESLA_MAX_MODULES + 1] = { false };
    int  numFound_ = 0;

    // --- BQ76PL536A UART framing (ported from BMSUtil) ---
    static uint8_t genCRC(const uint8_t *input, int len);
    void txFrame(uint8_t *data, uint8_t len, bool isWrite);
    int  rxReply(uint8_t *data, int maxLen, int timeoutMs = 15, int interByteMs = 5);
    int  txRx(uint8_t *data, uint8_t len, bool isWrite, uint8_t *ret, int retLen);

    // --- enumeration / poll ---
    void wakeBoards();
    void setupBoards();
    void findBoards();
    bool readModule(int addr, float cellV[TESLA_CELLS_PER_MOD],
                    float temp[TESLA_TEMPS_PER_MOD],
                    float &moduleV, uint8_t &faults);
};
