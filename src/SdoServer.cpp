// =============================================================================
// SdoServer.cpp - CANopen-style SDO server (node 5).
// =============================================================================
#include "SdoServer.h"
#include <string.h>
#include "bms_config.h"
#include "pool/PackManager.h"
#include "CANManager.h"
#include "Logger.h"

extern PackManager bms;
extern CANManager       can;
extern EEPROMSettings   settings;

// CANopen SDO abort codes
#define SDO_ABORT_NO_OBJECT   0x06020000u  // object does not exist
#define SDO_ABORT_NO_SUB      0x06090011u  // subindex does not exist
#define SDO_ABORT_TOGGLE      0x05030000u  // toggle bit not alternated
#define SDO_ABORT_CMD         0x05040001u  // command specifier not valid

static inline void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }
static inline void put32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}

// Fixed-point encoders for the SDO payload (scaled integers on the wire). Named
// so the scale factor and the narrowing cast live in one place, not at each site.
static inline uint16_t milliVolts(float v)    { return (uint16_t)(v * 1000.0f); }
static inline uint32_t milliVolts32(float v)  { return (uint32_t)(v * 1000.0f); }
static inline int32_t  milliAmps(float a)     { return (int32_t)(a * 1000.0f); }
static inline int16_t  deciDegC(float t)      { return (int16_t)(t * 10.0f); }
static inline uint16_t deciPercent(float pct) { return (uint16_t)(pct * 10.0f); }

// Copy a C string into a fixed 12-byte NUL-padded field (truncates at 12).
static inline void putLabel(uint8_t *p, const char *s)
{
    char tmp[12];
    memset(tmp, 0, sizeof(tmp));
    if (s)
        strncpy(tmp, s, sizeof(tmp));
    memcpy(p, tmp, sizeof(tmp));
}

SdoServer::SdoServer()
    : bufLen_(0), bufPos_(0), toggle_(false), active_(false),
      curIndex_(0), curSub_(0)
{
    memset(buf_, 0, sizeof(buf_));
}

void SdoServer::send(const uint8_t resp[8])
{
    can.sendFrame(settings.vehicleBus, SDO_SERVER_TX_COB, resp, 8);
}

void SdoServer::sendExpedited(uint16_t index, uint8_t sub, const uint8_t *d, uint8_t n)
{
    uint8_t resp[8] = {0};
    // scs=2, e=1, s=1, n=(4-len) unused bytes -> 0x43 | ((4-n)<<2)
    resp[0] = 0x43 | (uint8_t)((4 - n) << 2);
    put16(&resp[1], index);
    resp[3] = sub;
    for (uint8_t i = 0; i < n && i < 4; i++)
        resp[4 + i] = d[i];
    send(resp);
}

void SdoServer::sendInitSegmented(uint16_t index, uint8_t sub, uint32_t total)
{
    uint8_t resp[8] = {0};
    resp[0] = 0x41;             // scs=2, s=1, e=0 -> size in bytes 4..7
    put16(&resp[1], index);
    resp[3] = sub;
    put32(&resp[4], total);
    send(resp);
}

void SdoServer::sendAbort(uint16_t index, uint8_t sub, uint32_t code)
{
    uint8_t resp[8] = {0};
    resp[0] = 0x80;
    put16(&resp[1], index);
    resp[3] = sub;
    put32(&resp[4], code);
    send(resp);
}

// ---------------------------------------------------------------------------
// Object builders
// ---------------------------------------------------------------------------
uint8_t SdoServer::buildTopologyScalar(uint8_t sub, uint8_t out[4])
{
    // Totals are the ACTUAL sums over existing modules, so they stay correct even
    // if module geometry is mixed (they match the flattened cells/temps arrays).
    // cellsPerMod/tempsPerMod are representative scalars (first existing module);
    // for a uniform pack they describe every module, for a mixed pack a client
    // should read total_cells/total_temps instead.
    uint8_t  moduleCount = 0;
    uint8_t  cellsPerMod = 0, tempsPerMod = 0;
    uint16_t totalCells  = 0, totalTemps  = 0;
    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        if (moduleCount == 0) { cellsPerMod = m.getNumCells(); tempsPerMod = m.getNumTemps(); }
        moduleCount++;
        totalCells += m.getNumCells();
        totalTemps += m.getNumTemps();
    }
    switch (sub) {
        case 0: out[0] = 5; return 1;                 // highest subindex
        case 1: out[0] = moduleCount; return 1;
        case 2: out[0] = cellsPerMod; return 1;
        case 3: put16(out, totalCells); return 2;
        case 4: out[0] = tempsPerMod; return 1;
        case 5: put16(out, totalTemps); return 2;
        default: return 0;
    }
}

uint16_t SdoServer::buildCells(uint8_t *out)
{
    uint16_t pos = 0;
    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        for (int c = 0; c < m.getNumCells(); c++) {
            uint16_t mv = milliVolts(m.getCellVoltage(c));
            put16(&out[pos], mv);
            pos += 2;
        }
    }
    return pos;   // = 2 * total_cells
}

uint16_t SdoServer::buildTemps(uint8_t *out)
{
    uint16_t pos = 0;
    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        for (int t = 0; t < m.getNumTemps(); t++) {
            int16_t tv = deciDegC(m.getTemperature(t));
            put16(&out[pos], (uint16_t)tv);
            pos += 2;
        }
    }
    return pos;   // = 2 * total_temps
}

// 0x2020 Pack Detail - one coherent snapshot of every live module (geometry,
// faults, balance mask, temps, cells) with its header counts. Built in a single
// pass so a module dropping out cannot misalign it the way separate cell/temp
// transfers could. source_id = getBus() (the HTTP "bus" number; never renumbered).
uint16_t SdoServer::buildPackDetail(uint8_t *out)
{
    uint16_t pos = 8;        // header filled in after the module count is known
    uint8_t  moduleCount = 0;

    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        uint8_t nc = m.getNumCells();
        uint8_t nt = m.getNumTemps();
        out[pos + 0] = (uint8_t)m.getBus();        // source_id (== HTTP "bus")
        out[pos + 1] = (uint8_t)m.getAddress();
        out[pos + 2] = nc;
        out[pos + 3] = nt;
        out[pos + 4] = m.getFaults();
        out[pos + 5] = m.getAlerts();
        put16(&out[pos + 6], m.getBalanceMask());
        uint16_t rp = pos + 8;
        for (int t = 0; t < nt; t++) {
            put16(&out[rp], (uint16_t)deciDegC(m.getTemperature(t)));
            rp += 2;
        }
        for (int c = 0; c < nc; c++) {
            put16(&out[rp], milliVolts(m.getCellVoltage(c)));
            rp += 2;
        }
        pos = rp;
        moduleCount++;
    }

    uint16_t configured = (uint16_t)settings.numSeries * (uint16_t)settings.numParallel;
    uint32_t age        = bms.packDataAgeMs();
    out[0] = 1;                                                  // version
    out[1] = moduleCount;
    out[2] = (configured > 255) ? 255 : (uint8_t)configured;    // configured modules
    out[3] = 0;                                                 // reserved
    put16(&out[4], (age > 0xFFFF) ? 0xFFFF : (uint16_t)age);    // data_age_ms
    put16(&out[6], 0);                                          // reserved
    return pos;
}

// 0x2021 Names - human labels, read only when the module set changes. The
// source label is sent ONCE per source_id (not repeated per module); the slave
// label genuinely varies per module, so it stays keyed by (source_id, addr).
uint16_t SdoServer::buildNames(uint8_t *out)
{
    // Part 1: distinct sources, each label once, keyed by source_id (== bus).
    uint16_t pos = 2;        // [0]=version [1]=source_count
    uint8_t  sourceCount = 0;
    uint8_t  seen[BMS_MAX_MODULES];

    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        uint8_t sid = (uint8_t)m.getBus();
        bool dup = false;
        for (int i = 0; i < sourceCount; i++)
            if (seen[i] == sid) { dup = true; break; }
        if (dup)
            continue;
        if (sourceCount < (int)sizeof(seen))
            seen[sourceCount] = sid;
        out[pos++] = sid;
        putLabel(&out[pos], bms.getSourceLabel(sid));
        pos += 12;
        sourceCount++;
    }
    out[1] = sourceCount;

    // Part 2: per-module slave label, keyed by (source_id, addr).
    uint16_t mcPos = pos++;      // module_count byte, filled after the loop
    uint8_t  moduleCount = 0;
    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        out[pos++] = (uint8_t)m.getBus();
        out[pos++] = (uint8_t)m.getAddress();
        putLabel(&out[pos], m.getLocalLabel());
        pos += 12;
        moduleCount++;
    }
    out[mcPos] = moduleCount;

    out[0] = 1;                  // version
    return pos;
}

uint16_t SdoServer::buildSummary(uint8_t *out)
{
    memset(out, 0, 36);

    float    minV = 1e9f, maxV = -1e9f;
    int      minVi = 0, maxVi = 0;
    float    minT = 1e9f, maxT = -1e9f;
    int      minTi = 0, maxTi = 0;
    uint32_t faults = 0;
    int      cellIdx = 0, tempIdx = 0;

    for (int g = 1; g <= bms.getPoolCount(); g++) {
        BMSModule &m = bms.getModule(g);
        if (!m.isExisting())
            continue;
        for (int c = 0; c < m.getNumCells(); c++) {
            float v = m.getCellVoltage(c);
            if (v >= 0.5f) {   // skip unpopulated / not-yet-received cells
                if (v < minV) { minV = v; minVi = cellIdx; }
                if (v > maxV) { maxV = v; maxVi = cellIdx; }
            }
            cellIdx++;
        }
        for (int t = 0; t < m.getNumTemps(); t++) {
            float tv = m.getTemperature(t);
            if (tv > -70.0f) {
                if (tv < minT) { minT = tv; minTi = tempIdx; }
                if (tv > maxT) { maxT = tv; maxTi = tempIdx; }
            }
            tempIdx++;
        }
        uint8_t f = m.getFaults(), a = m.getAlerts();
        if (f & 0x01)
            faults |= (1u << 0);  // cell overvoltage
        if (f & 0x02)
            faults |= (1u << 1);  // cell undervoltage
        if (a & 0x01)
            faults |= (1u << 2);  // over-temp
        if (a & 0x02)
            faults |= (1u << 3);  // under-temp
    }

    uint16_t cmin   = (minV > 1e8f)  ? 0 : milliVolts(minV);
    uint16_t cmax   = (maxV < -1e8f) ? 0 : milliVolts(maxV);
    uint16_t cdelta = (cmax >= cmin) ? (uint16_t)(cmax - cmin) : 0;
    int16_t  tmin   = (minT > 1e8f)  ? 0 : deciDegC(minT);
    int16_t  tmax   = (maxT < -1e8f) ? 0 : deciDegC(maxT);

    put32(&out[0],  milliVolts32(bms.getPackVoltage()));              // pack_mV
    put32(&out[4],  (uint32_t)milliAmps(can.getCanCurrentA()));       // pack_mA (+=discharge)
    put16(&out[8],  deciPercent(bms.getSoCPercent()));               // soc 0.1%
    put16(&out[10], 1000);                                             // soh 0.1% (100%)
    put16(&out[12], cmin);
    put16(&out[14], cmax);
    put16(&out[16], cdelta);
    put16(&out[18], (uint16_t)minVi);
    put16(&out[20], (uint16_t)maxVi);
    put16(&out[22], (uint16_t)tmin);
    put16(&out[24], (uint16_t)tmax);
    put16(&out[26], (uint16_t)minTi);
    put16(&out[28], (uint16_t)maxTi);
    put16(&out[30], 0);                                                // balancing_count (not tracked)
    put32(&out[32], faults);
    return 36;
}

// ---------------------------------------------------------------------------
// Request handling
// ---------------------------------------------------------------------------
void SdoServer::handleInitiateUpload(uint16_t index, uint8_t sub)
{
    if (index == 0x2000) {                 // Topology - expedited scalars
        uint8_t d[4] = {0};
        uint8_t n = buildTopologyScalar(sub, d);
        if (n == 0)
            sendAbort(index, sub, SDO_ABORT_NO_SUB);
        else
            sendExpedited(index, sub, d, n);
        return;
    }

    uint16_t len = 0;
    if (index == 0x2002)
        len = buildSummary(buf_);
    else if (index == 0x2010) len = buildCells(buf_);
    else if (index == 0x2011) len = buildTemps(buf_);
    else if (index == 0x2020) len = buildPackDetail(buf_);
    else if (index == 0x2021) len = buildNames(buf_);
    else { sendAbort(index, sub, SDO_ABORT_NO_OBJECT); return; }

    // All are > 4 bytes -> segmented upload.
    bufLen_   = len;
    bufPos_   = 0;
    toggle_   = false;
    active_   = true;
    curIndex_ = index;
    curSub_   = sub;
    sendInitSegmented(index, sub, len);
}

void SdoServer::handleUploadSegment(uint8_t cmd)
{
    if (!active_) { sendAbort(curIndex_, curSub_, SDO_ABORT_CMD); return; }

    bool clientToggle = (cmd & 0x10) != 0;
    if (clientToggle != toggle_) {
        sendAbort(curIndex_, curSub_, SDO_ABORT_TOGGLE);
        active_ = false;
        return;
    }

    uint16_t remaining = bufLen_ - bufPos_;
    uint8_t  seglen    = (remaining > 7) ? 7 : (uint8_t)remaining;
    bool     last      = (bufPos_ + seglen >= bufLen_);

    uint8_t resp[8] = {0};
    // scs=0, toggle in bit4, n=(7-seglen) unused bytes in bits3..1, c=last in bit0
    resp[0] = (toggle_ ? 0x10 : 0x00) | (uint8_t)((7 - seglen) << 1) | (last ? 0x01 : 0x00);
    memcpy(&resp[1], &buf_[bufPos_], seglen);
    send(resp);

    bufPos_ += seglen;
    toggle_  = !toggle_;
    if (last)
        active_ = false;
}

void SdoServer::handleRequest(const uint8_t *data, uint8_t len)
{
    if (len < 1)
        return;
    uint8_t ccs = data[0] & 0xE0;
    if (data[0] == 0x80) {           // client abort - drop any transfer
        active_ = false;
    } else if (ccs == 0x40) {        // initiate upload
        handleInitiateUpload((uint16_t)(data[1] | (data[2] << 8)), data[3]);
    } else if (ccs == 0x60) {        // upload segment
        handleUploadSegment(data[0]);
    } else {
        sendAbort(0, 0, SDO_ABORT_CMD);
    }
}
