// =============================================================================
// PackManager.cpp - module pool + pack-level aggregation (see PackManager.h).
//
// Implements the ModulePool write side (sources publish readings in) and
// recomputePack() (aggregates the pool). Geometry-neutral: uses each module's
// own numCells/numTemps, no CAN/transport or dialect knowledge. Fault detection
// is threshold-based (OV/UV/OT/UT) - generic, for slaves with no fault register.
// =============================================================================
#include "PackManager.h"
#include "Logger.h"      // Logger + SERIALCONSOLE fallback
#include <Arduino.h>     // millis(), String

// Global status strings populated here; read by the app's WiFi/serial output.
String bms_status;
String bms_modules_text;

PackManager::PackManager()
{
    for (int i = 0; i <= BMS_MAX_MODULES; i++) {
        modules[i].setExists(false);
        seenMs[i] = 0;
    }
    allocCount      = 0;
    srcLabelCount   = 0;
    packVolt        = 0.0f;
    lowCellVolt     = 5.0f;
    highCellVolt    = 0.0f;
    lowestPackVolt  = 1000.0f;
    highestPackVolt = 0.0f;
    numFoundModules = 0;
    seriesCellCount = 0;
    lastValidMs     = 0;
    Pstring         = 1;
    batteryID       = 1;
    isFaulted       = false;
    balanceInhibit  = false;
}

void PackManager::setConfig(const PackConfig &c) { cfg = c; }

// ---------------------------------------------------------------------------
// ModulePool write side - acquisition sources publish readings here. Slots are
// allocated dynamically by (sourceId, localIndex); handle = slot index.
// ---------------------------------------------------------------------------
int PackManager::upsertModule(uint8_t sourceId, uint16_t localIndex,
                              uint8_t numCells, uint8_t numTemps)
{
    // Already allocated?
    for (int g = 1; g <= allocCount; g++) {
        if (modules[g].getBus() == sourceId &&
            modules[g].getAddress() == (int)localIndex) {
            modules[g].setNumCells(numCells);
            modules[g].setNumTemps(numTemps);
            return g;
        }
    }
    if (allocCount >= BMS_MAX_MODULES)
        return -1;  // pool full
    int g = ++allocCount;
    modules[g].setBus(sourceId);
    modules[g].setAddress((int)localIndex);
    modules[g].setNumCells(numCells);
    modules[g].setNumTemps(numTemps);
    return g;
}

void PackManager::setCell(int handle, uint8_t cell, float volts)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        modules[handle].setCellVoltage(cell, volts);
}

void PackManager::setTemp(int handle, uint8_t idx, float degC)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        modules[handle].setTemperature(idx, degC);
}

void PackManager::markSeen(int handle, uint32_t lastSeenMs)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        seenMs[handle] = lastSeenMs;
}

void PackManager::setFlags(int handle, uint32_t flags)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        modules[handle].setFaults((uint8_t)flags);
}

void PackManager::setSourceLabel(uint8_t sourceId, const char *label)
{
    if (!label)
        return;
    for (int i = 0; i < srcLabelCount; i++) {         // update existing
        if (srcLabels[i].id == sourceId) { srcLabels[i].label = label; return; }
    }
    if (srcLabelCount >= BMS_MAX_SOURCES)
        return;  // registry full
    srcLabels[srcLabelCount].id    = sourceId;
    srcLabels[srcLabelCount].label = label;
    srcLabelCount++;
}

const char *PackManager::getSourceLabel(uint8_t sourceId) const
{
    for (int i = 0; i < srcLabelCount; i++) {
        if (srcLabels[i].id == sourceId)
            return srcLabels[i].label;
    }
    return "";
}

void PackManager::setSlaveLabel(int handle, const char *label)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        modules[handle].setLocalLabel(label);
}

void PackManager::setBalanceMask(int handle, uint16_t mask)
{
    if (handle >= 1 && handle <= BMS_MAX_MODULES)
        modules[handle].setBalanceMask(mask);
}

// ---------------------------------------------------------------------------
// recomputePack - aggregate the current pool into pack-level values.
// Call once per cycle after sources have serviced. Geometry-neutral.
// ---------------------------------------------------------------------------
void PackManager::recomputePack()
{
    // Accumulate into LOCALS, then commit atomically. Two reasons:
    //  1. A concurrent reader (the async WiFi /api/data task) must never catch a
    //     half-rebuilt packVolt -- zeroing packVolt up front would let a reader
    //     landing mid-rebuild see 0 V.
    //  2. An empty pass (every module aged out, or a CAN bus-off recovery) must
    //     HOLD the last-good snapshot, not clobber the pack to 0. A 0 here blanks
    //     SoC *and* pack downstream because SoC is derived from packV in the TX.
    const uint32_t now = millis();
    float    pv         = 0.0f;
    float    lo         = 9999.0f;
    float    hi         = 0.0f;
    int      nfound     = 0;
    int      ncfound    = 0;   // total cells across live modules (series count)
    uint32_t newestSeen = 0;

    for (int x = 1; x <= allocCount; x++) {
        bool alive = (seenMs[x] != 0) && ((now - seenMs[x]) < 3000);
        modules[x].setExists(alive);
        if (!alive)
            continue;

        nfound++;
        if (seenMs[x] > newestSeen)
            newestSeen = seenMs[x];

        // Module voltage = sum of its own cells (geometry-neutral).
        float modV = 0.0f;
        int   nc   = modules[x].getNumCells();
        ncfound += nc;
        for (int c = 0; c < nc; c++)
            modV += modules[x].getCellVoltage(c);
        modules[x].setModuleVoltage(modV);

        pv += modV;
        float mlo = modules[x].getLowCellV();
        float mhi = modules[x].getHighCellV();
        if (mlo > 0.0f && mlo < lo)
            lo = mlo;
        if (mhi > hi)
            hi = mhi;
    }

    // Apply parallel string divisor
    if (Pstring > 1)
        pv /= Pstring;

    // Empty pass -> hold last-good. packDataAgeMs() keeps climbing off the last
    // valid reading, so the CAN TX throws the pack out once it is too stale
    // rather than freezing a stale (or zero) value on the bus forever.
    if (nfound == 0) {
        char hbuf[96];
        snprintf(hbuf, sizeof(hbuf),
                 "Pack HELD (no live modules, age %lums) last:%.2fV",
                 (unsigned long)packDataAgeMs(), packVolt);
        bms_status = String(hbuf);
        return;
    }

    // Good pass -> commit the rebuilt snapshot atomically.
    packVolt        = pv;
    lowCellVolt     = lo;
    highCellVolt    = hi;
    numFoundModules = nfound;
    seriesCellCount = (Pstring > 1) ? (ncfound / Pstring) : ncfound;
    lastValidMs     = newestSeen ? newestSeen : now;

    if (packVolt > highestPackVolt)
        highestPackVolt = packVolt;
    if (packVolt < lowestPackVolt && packVolt > 0.0f)
        lowestPackVolt = packVolt;

    // After populating, run threshold fault detection
    checkFaults();

    // Update status strings for WiFi/serial output
    char buf[128];
    snprintf(buf, sizeof(buf),
             "SoC:%.0f%% Pack:%.2fV Lo:%.3fV Hi:%.3fV dV:%.0fmV Mods:%d %s",
             getSoCPercent(), packVolt, lowCellVolt, highCellVolt,
             (highCellVolt - lowCellVolt) * 1000.0f,
             numFoundModules,
             isFaulted ? "FAULTED" : "OK");
    bms_status = String(buf);

    bms_modules_text = "";
    for (int x = 1; x <= allocCount; x++) {
        if (modules[x].isExisting()) {
            snprintf(buf, sizeof(buf),
                     "Mod%d: %.2fV lo:%.3fV hi:%.3fV T:%.1f/%.1fC\n",
                     x, modules[x].getModuleVoltage(),
                     modules[x].getLowCellV(), modules[x].getHighCellV(),
                     modules[x].getTemperature(0), modules[x].getTemperature(1));
            bms_modules_text += buf;
        }
    }
}

// ---------------------------------------------------------------------------
// checkFaults - generic threshold-based fault detection (OV/UV/OT/UT).
// ---------------------------------------------------------------------------
void PackManager::checkFaults()
{
    isFaulted = false;
    for (int x = 1; x <= allocCount; x++) {
        if (!modules[x].isExisting())
            continue;
        uint8_t f = 0, a = 0;
        int ncells = modules[x].getNumCells();
        for (int c = 0; c < ncells; c++) {
            float v = modules[x].getCellVoltage(c);
            if (v > 0.1f) {  // ignore unpopulated / not-yet-received
                if (v > cfg.overV)  { f |= 0x01; }
                if (v < cfg.underV) { f |= 0x02; }
            }
        }
        float hi = modules[x].getHighTemp();
        float lo = modules[x].getLowTemp();
        if (hi > cfg.overT)  { a |= 0x01; }
        if (lo < cfg.underT) { a |= 0x02; }
        modules[x].setFaults(f);
        modules[x].setAlerts(a);
        if (f || a)
            isFaulted = true;
    }
}

// ---------------------------------------------------------------------------
// Accessors
// ---------------------------------------------------------------------------
float PackManager::getPackVoltage()    const { return packVolt; }
float PackManager::getLowCellVolt()    const { return (lowCellVolt < 9999.0f) ? lowCellVolt : 0.0f; }
float PackManager::getHighCellVolt()   const { return highCellVolt; }
int   PackManager::getNumModules()     const { return numFoundModules; }
int   PackManager::getSeriesCellCount() const { return seriesCellCount; }
int   PackManager::getPoolCount()      const { return allocCount; }
uint32_t PackManager::packDataAgeMs()  const { return lastValidMs ? (millis() - lastValidMs) : 0xFFFFFFFFu; }
bool  PackManager::isFaultedState()    const { return isFaulted; }
bool  PackManager::getBalanceInhibit() const { return balanceInhibit; }
void  PackManager::setBalanceInhibit(bool inhibit) { balanceInhibit = inhibit; }

int   PackManager::suggestedBleedTargetMv() const
{
    // lowCellVolt is always >= 0, so +0.5 before truncation rounds to nearest.
    return (int)(getLowCellVolt() * 1000.0f + 0.5f) + BLEED_MARGIN_MV;
}
void  PackManager::setBatteryID(int id)  { batteryID = id; }
void  PackManager::setPstrings(int p)    { Pstring = (p > 0) ? p : 1; }

BMSModule& PackManager::getModule(int handle)
{
    if (handle < 0 || handle > BMS_MAX_MODULES)
        return modules[0];
    return modules[handle];
}

void PackManager::setSensors(int sensor, float ignoreV)
{
    for (int x = 1; x <= BMS_MAX_MODULES; x++) {
        modules[x].settempsensor(sensor);
        modules[x].setIgnoreCell(ignoreV);
    }
}

float PackManager::getAvgTemperature() const
{
    float sum = 0.0f;
    int   cnt = 0;
    for (int x = 1; x <= allocCount; x++) {
        if (modules[x].isExisting()) {
            float t = modules[x].getAvgTemp();
            if (t > -70.0f) { sum += t; cnt++; }
        }
    }
    return (cnt > 0) ? sum / cnt : 0.0f;
}

float PackManager::getLowTemperature() const
{
    float sum = 0.0f;
    int   cnt = 0;
    for (int x = 1; x <= allocCount; x++) {
        if (modules[x].isExisting()) {
            float t = modules[x].getLowTemp();
            if (t > -70.0f) { sum += t; cnt++; }
        }
    }
    return (cnt > 0) ? sum / cnt : 0.0f;
}

float PackManager::getHighTemperature() const
{
    float sum = 0.0f;
    int   cnt = 0;
    for (int x = 1; x <= allocCount; x++) {
        if (modules[x].isExisting()) {
            float t = modules[x].getHighTemp();
            if (t > -70.0f) { sum += t; cnt++; }
        }
    }
    return (cnt > 0) ? sum / cnt : 0.0f;
}

float PackManager::getAvgCellVolt() const
{
    float sum = 0.0f;
    int   cnt = 0;
    for (int x = 1; x <= allocCount; x++) {
        if (modules[x].isExisting()) { sum += modules[x].getAverageV(); cnt++; }
    }
    return (cnt > 0) ? sum / cnt : 0.0f;
}

float PackManager::getSoCPercent() const
{
    float lo = cfg.socLoV;
    float hi = cfg.socHiV;
    // Divide the pack voltage by the modules actually detected, not a configured
    // series count, so packV/ns is the true average per module. Fall back to the
    // configured count before the first discovery pass.
    int   ns = (numFoundModules > 0) ? numFoundModules
                                     : ((cfg.numSeries > 0) ? cfg.numSeries : 1);
    if (hi <= lo || ns == 0)
        return 0.0f;
    float v = packVolt / (float)ns;
    float soc = (v - lo) * 100.0f / (hi - lo);
    if (soc > 100.0f)
        soc = 100.0f;
    if (soc < 0.0f)
        soc = 0.0f;
    return soc;
}

// ---------------------------------------------------------------------------
// printPackSummary / printPackDetails
// ---------------------------------------------------------------------------
void PackManager::printPackSummary()
{
    Logger::console("================ Pack Status: %s =============", isFaulted ? "FAULTED " : "No Faults");
    Logger::console("Modules:%d  Pack:%.2fV  AvgCell:%.3fV  AvgTemp:%.1fC  SoC:%.0f%%",
                    numFoundModules, packVolt, getAvgCellVolt(),
                    getAvgTemperature(), getSoCPercent());
    Logger::console("CellLo:%.3fV  CellHi:%.3fV  Delta:%.0fmV",
                    getLowCellVolt(), highCellVolt,
                    (highCellVolt - getLowCellVolt()) * 1000.0f);
    Logger::console("");
    for (int y = 1; y <= allocCount; y++) {
        if (!modules[y].isExisting())
            continue;
        uint8_t f = modules[y].getFaults();
        uint8_t a = modules[y].getAlerts();
        Logger::console("Mod #%d  %.2fV  lo:%.3fV hi:%.3fV  T:%.1f/%.1fC%s%s",
                        y,
                        modules[y].getModuleVoltage(),
                        modules[y].getLowCellV(), modules[y].getHighCellV(),
                        modules[y].getTemperature(0), modules[y].getTemperature(1),
                        f ? "  [FAULT]" : "",
                        a ? "  [ALERT]" : "");
    }
    Logger::console("=====================================================");
}

void PackManager::printPackDetails()
{
    Logger::console("================ Pack Details: %s =============", isFaulted ? "FAULTED " : "No Faults");
    for (int y = 1; y <= allocCount; y++) {
        if (!modules[y].isExisting())
            continue;
        int ncells = modules[y].getNumCells();
        int ntemps = modules[y].getNumTemps();
        SERIALCONSOLE.printf("Mod #%d  %.3fV", y, modules[y].getModuleVoltage());
        for (int c = 0; c < ncells; c++) {
            SERIALCONSOLE.printf("  C%02d:%.3fV", c + 1, modules[y].getCellVoltage(c));
            if (c == 5)
                SERIALCONSOLE.print("\n       ");
        }
        SERIALCONSOLE.print("  T:");
        for (int t = 0; t < ntemps; t++)
            SERIALCONSOLE.printf("%.1fC ", modules[y].getTemperature(t));
        SERIALCONSOLE.print("\n");
    }
    Logger::console("=====================================================");
}
