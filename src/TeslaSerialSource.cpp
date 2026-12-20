// =============================================================================
// TeslaSerialSource.cpp - Tesla/BQ76PL536A CMU UART acquisition (see header).
//
// Ported from robertwa1974/M5Dial-BMS (TeslaBMS lineage): BMSUtil framing,
// BMSModule::readModuleValues ADC decode, BMSModuleManager enumeration. The
// wire protocol, CRC, scaling constants and Steinhart-Hart coefficients are
// unchanged; the plumbing is rewired to fill PolyBMS's ModulePool.
// =============================================================================
#include "TeslaSerialSource.h"
#include "pool/ModulePool.h"
#include "Logger.h"
#include <HardwareSerial.h>
#include <math.h>
#include <stdio.h>

// --- BQ76PL536A register map (from the TeslaBMS config) ---
#define REG_ALERT_STATUS  0x20
#define REG_FAULT_STATUS  0x21
#define REG_ADC_CTRL      0x30
#define REG_IO_CTRL       0x31
#define REG_ADC_CONV      0x34
#define REG_ADDR_CTRL     0x3B
#define REG_GPAI          0x01

// =============================================================================
// Framing (ported from BMSUtil)
// =============================================================================
uint8_t TeslaSerialSource::genCRC(const uint8_t *input, int len)
{
    uint8_t generator = 0x07;
    uint8_t crc = 0;
    for (int x = 0; x < len; x++) {
        crc ^= input[x];
        for (int i = 0; i < 8; i++) {
            if (crc & 0x80)
                crc = (uint8_t)((crc << 1) ^ generator);
            else
                crc <<= 1;
        }
    }
    return crc;
}

void TeslaSerialSource::txFrame(uint8_t *data, uint8_t len, bool isWrite)
{
    if (!serial_)
        return;
    uint8_t orig     = data[0];
    uint8_t addrByte = data[0];
    if (isWrite)
        addrByte |= 1;

    serial_->write(addrByte);
    serial_->write(&data[1], len - 1);
    data[0] = addrByte;
    if (isWrite)
        serial_->write(genCRC(data, len));
    data[0] = orig;
}

int TeslaSerialSource::rxReply(uint8_t *data, int maxLen, int timeoutMs, int interByteMs)
{
    if (!serial_)
        return 0;
    int numBytes = 0;
    uint32_t deadline = millis() + timeoutMs;
    while (millis() < deadline && numBytes < maxLen) {
        if (serial_->available()) {
            data[numBytes++] = serial_->read();
            deadline = millis() + interByteMs;   // reset window after each byte
        }
    }
    while (serial_->available())
        serial_->read();  // flush overrun
    return numBytes;
}

int TeslaSerialSource::txRx(uint8_t *data, uint8_t len, bool isWrite,
                            uint8_t *ret, int retLen)
{
    int attempts = 1, got = 0;
    while (attempts < 4) {
        txFrame(data, len, isWrite);
        delay(2 * ((retLen / 8) + 1));
        got = rxReply(ret, retLen);
        if (got == retLen)
            return got;
        attempts++;
    }
    return got;   // caller checks vs expected length
}

// =============================================================================
// Enumeration (ported from BMSModuleManager wake/renumber/setup/find)
// =============================================================================
void TeslaSerialSource::wakeBoards()
{
    uint8_t p[3], buff[8];
    p[0] = 0x7F; p[1] = REG_IO_CTRL; p[2] = 0x00;          // clear sleep bit
    txFrame(p, 3, true); delay(2); rxReply(buff, 8);
    p[1] = REG_ALERT_STATUS; p[2] = 0x04;
    txFrame(p, 3, true); delay(2); rxReply(buff, 8);
    p[2] = 0x00;
    txFrame(p, 3, true); delay(2); rxReply(buff, 8);
}

void TeslaSerialSource::setupBoards()
{
    uint8_t p[3], buff[10];
    while (true) {
        p[0] = 0; p[1] = 0; p[2] = 1;
        if (txRx(p, 3, false, buff, 4) != 4)
            break;
        if (!(buff[0] == 0x80 && buff[1] == 0 && buff[2] == 1))
            break;

        // An unaddressed module answered broadcast - give it the next free addr.
        for (int y = 1; y <= TESLA_MAX_MODULES; y++) {
            if (!exists_[y]) {
                p[0] = 0; p[1] = REG_ADDR_CTRL; p[2] = y | 0x80;
                txFrame(p, 3, true); delay(3);
                if (rxReply(buff, 10) > 2 &&
                    buff[0] == 0x81 && buff[1] == REG_ADDR_CTRL &&
                    buff[2] == (y + 0x80)) {
                    exists_[y] = true; numFound_++;
                    Logger::debug("Tesla: address %i assigned", y);
                }
                break;
            }
        }
    }
}

void TeslaSerialSource::findBoards()
{
    uint8_t p[3], buff[8];
    numFound_ = 0;
    p[1] = 0; p[2] = 1;
    for (int x = 1; x <= TESLA_MAX_MODULES; x++) {
        exists_[x] = false;
        p[0] = x << 1;
        txFrame(p, 3, false); delay(20);
        if (rxReply(buff, 8) > 4 &&
            buff[0] == (x << 1) && buff[1] == 0 && buff[2] == 1 && buff[4] > 0) {
            exists_[x] = true; numFound_++;
            Logger::debug("Tesla: found module at address %X", x);
        }
        delay(5);
    }
    Logger::info("Tesla: findBoards complete, %i modules", numFound_);
}

void TeslaSerialSource::reenumerate()
{
    uint8_t p[3], buff[8];
    for (int y = 1; y <= TESLA_MAX_MODULES; y++)
        exists_[y] = false;
    numFound_ = 0;

    int attempts = 1;
    while (attempts < 3) {
        p[0] = 0x3F << 1; p[1] = 0x3C; p[2] = 0xA5;   // broadcast reset
        txFrame(p, 3, true); delay(100); rxReply(buff, 8);
        if (buff[0] == 0x7F && buff[1] == 0x3C && buff[2] == 0xA5 && buff[3] == 0x57)
            break;
        attempts++;
    }
    setupBoards();
    findBoards();
}

// =============================================================================
// Per-module ADC read (ported from BMSModule::readModuleValues)
// =============================================================================
bool TeslaSerialSource::readModule(int addr, float cellV[TESLA_CELLS_PER_MOD],
                                   float temp[TESLA_TEMPS_PER_MOD],
                                   float &moduleV, uint8_t &faults)
{
    uint8_t p[4], buff[50];

    // Fault/alert status (4 bytes from REG_ALERT_STATUS).
    p[0] = addr << 1; p[1] = REG_ALERT_STATUS; p[2] = 0x04;
    txRx(p, 3, false, buff, 7);
    faults = buff[4];   // REG_FAULT_STATUS

    p[0] = addr << 1;
    p[1] = REG_ADC_CTRL; p[2] = 0b00111101;       // auto mode, all inputs
    txRx(p, 3, true, buff, 3);
    p[1] = REG_IO_CTRL;  p[2] = 0b00000011;        // enable temp VSS pins
    txRx(p, 3, true, buff, 3);
    p[1] = REG_ADC_CONV; p[2] = 1;                 // start conversion
    txRx(p, 3, true, buff, 3);

    // 18 data bytes: 2B moduleV + 6x2B cellV + 2x2B temp -> 22B response.
    p[1] = REG_GPAI; p[2] = 0x12;
    int retLen = txRx(p, 3, false, buff, 22);

    uint8_t calcCRC = genCRC(buff, retLen - 1);
    if (retLen != 22 || buff[21] != calcCRC) {
        Logger::error("Tesla: bad response mod %i len=%i crc=%X/%X",
                      addr, retLen, buff[21], calcCRC);
        return false;
    }
    if (!(buff[0] == (addr << 1) && buff[1] == REG_GPAI && buff[2] == 0x12))
        return false;

    moduleV = (buff[3] * 256 + buff[4]) * 0.002034609f;
    for (int i = 0; i < TESLA_CELLS_PER_MOD; i++)
        cellV[i] = (buff[5 + i * 2] * 256 + buff[6 + i * 2]) * 0.000381493f;

    // Steinhart-Hart (both thermistors). Disconnected sensors read very low.
    float tt, tc;
    tt = (1.78f / ((buff[17] * 256 + buff[18] + 2) / 33046.0f) - 3.57f) * 1000.0f;
    tc = 1.0f / (0.0007610373573f + 0.0002728524832f * logf(tt)
                 + powf(logf(tt), 3) * 0.0000001022822735f);
    temp[0] = tc - 273.15f;

    tt = (1.78f / ((buff[19] * 256 + buff[20] + 9) / 33068.0f) - 3.57f) * 1000.0f;
    tc = 1.0f / (0.0007610373573f + 0.0002728524832f * logf(tt)
                 + powf(logf(tt), 3) * 0.0000001022822735f);
    temp[1] = tc - 273.15f;

    return true;
}

// =============================================================================
// ModuleSource interface
// =============================================================================
bool TeslaSerialSource::begin(ModulePool &pool)
{
    pool_ = &pool;
    pool.setSourceLabel(sourceId_, "TESLA");

    serial_ = new HardwareSerial(uartNum_);
    serial_->begin(baud_, SERIAL_8N1, rxPin_, txPin_);
    delay(10);
    while (serial_->available())
        serial_->read();
    Logger::info("Tesla UART%u up (rx=%d tx=%d @%lu)",
                 uartNum_, rxPin_, txPin_, (unsigned long)baud_);

    wakeBoards();
    reenumerate();
    return true;
}

void TeslaSerialSource::service()
{
    if (!pool_ || !serial_)
        return;

    for (int a = 1; a <= TESLA_MAX_MODULES; a++) {
        if (!exists_[a])
            continue;

        float cellV[TESLA_CELLS_PER_MOD], temp[TESLA_TEMPS_PER_MOD], modV;
        uint8_t faults;
        if (!readModule(a, cellV, temp, modV, faults))
            continue;

        int h = pool_->upsertModule(sourceId_, (uint16_t)a,
                                    TESLA_CELLS_PER_MOD, TESLA_TEMPS_PER_MOD);
        if (h < 0)
            continue;

        char lbl[12];
        snprintf(lbl, sizeof(lbl), "TMOD%d", a);
        pool_->setSlaveLabel(h, lbl);

        for (int c = 0; c < TESLA_CELLS_PER_MOD; c++)
            pool_->setCell(h, (uint8_t)c, cellV[c]);
        pool_->setTemp(h, 0, temp[0]);
        pool_->setTemp(h, 1, temp[1]);
        pool_->setFlags(h, faults);
        pool_->setBalanceMask(h, 0);       // BQ read does not report per-cell bleed
        pool_->markSeen(h, millis());
    }
}
