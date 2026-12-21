#pragma once
// =============================================================================
// PackManager.h - the module pool + pack-level aggregation (lib/bms-core).
//
// Slave- and transport-agnostic. Acquisition sources (e.g. CanI3Source) write
// readings in via the ModulePool interface; recomputePack() aggregates whatever
// is in the pool - pack voltage, min/avg/max cell and temperature, SoC, and
// threshold fault detection - all from each module's own geometry. Module slots
// are allocated dynamically by (sourceId, localIndex): no per-bus / per-module
// geometry is assumed. Runtime parameters come from an injected PackConfig, so
// the core carries no app config (no EEPROMSettings / bms_config.h).
// =============================================================================
#include "model/BMSModule.h"
#include "pool/ModulePool.h"
#include "pool/pool_config.h"
#include "pool/PackConfig.h"

class PackManager : public ModulePool
{
public:
    PackManager();

    // Inject runtime parameters (thresholds, SoC range). Call on startup and
    // whenever the app's settings change.
    void setConfig(const PackConfig &cfg);

    // --- ModulePool write side (called by acquisition sources) -------------
    // sourceId + localIndex identify a module; the pool allocates a slot the
    // first time a given pair is seen. handle = slot index (>=1), or -1 if full.
    int  upsertModule(uint8_t sourceId, uint16_t localIndex,
                      uint8_t numCells, uint8_t numTemps) override;
    void setCell(int handle, uint8_t cell, float volts) override;
    void setTemp(int handle, uint8_t idx,  float degC)  override;
    void markSeen(int handle, uint32_t lastSeenMs)      override;
    void setFlags(int handle, uint32_t flags)           override;
    void setSourceLabel(uint8_t sourceId, const char *label) override;
    void setSlaveLabel(int handle, const char *label) override;
    void setBalanceMask(int handle, uint16_t mask) override;

    // UI/log label for a sourceId ("" if the source never registered one).
    const char *getSourceLabel(uint8_t sourceId) const;

    // Aggregate the current pool contents into pack-level values. Call once per
    // cycle after sources have serviced. Holds last-good on an all-stale pass.
    void recomputePack();

    // Threshold fault detection (called by recomputePack())
    void checkFaults();

    // Pack-level data
    float   getPackVoltage()      const;
    float   getAvgTemperature()   const;
    float   getHighTemperature()  const;
    float   getLowTemperature()   const;
    float   getAvgCellVolt()      const;
    float   getLowCellVolt()      const;
    float   getHighCellVolt()     const;
    int     getNumModules()       const;   // ALIVE modules in the last pass
    // Total cells in series across the live pack (sum of each module's cell
    // count, divided by parallel strings). This is the real series count the
    // vehicle voltage limits (0x351) must scale by - NOT the module count.
    int     getSeriesCellCount()  const;
    int     getPoolCount()        const;   // allocated slots (iteration bound for getModule())
    bool    isFaultedState()      const;
    // ms since the last pass that had >=1 live module (0xFFFFFFFF if never valid).
    // Lets the CAN TX throw out pack data once it is too stale to trust.
    uint32_t packDataAgeMs()      const;

    // Per-module accessor by slot handle (1-based). Out-of-range returns the
    // index-0 sentinel.
    BMSModule& getModule(int handle);

    // Configuration
    void setBatteryID(int id);
    void setPstrings(int p);
    void setSensors(int sensor, float ignoreV);

    // Balance inhibit (drive mode or CAN charger heartbeat timeout)
    void setBalanceInhibit(bool inhibit);
    bool getBalanceInhibit()      const;

    // Suggested passive-bleed target in mV: bleed the high cells down to just
    // above the pack's lowest cell. The margin is hysteresis so we aim a touch
    // above the absolute floor rather than chasing it. Pack-level policy, so
    // every trigger surface (web, SDO, serial) uses the same number instead of
    // each re-deriving it. The transport layer (e.g. i3) just applies it.
    static constexpr int BLEED_MARGIN_MV = 5;
    int  suggestedBleedTargetMv() const;

    // Serial console debug output
    void printPackSummary();
    void printPackDetails();

    // SoC derived from pack voltage on demand (not coulomb-counted; nothing persisted)
    float getSoCPercent() const;

private:
    BMSModule modules[BMS_MAX_MODULES + 1];   // 1-based slot handle; [0] = sentinel
    uint32_t  seenMs[BMS_MAX_MODULES + 1];    // markSeen() timestamp per slot (0 = never)
    int       allocCount;                     // highest slot allocated so far

    // sourceId -> label registry (small linear set; labels are string literals)
    struct SourceLabel { uint8_t id; const char *label; };
    SourceLabel srcLabels[BMS_MAX_SOURCES];
    int         srcLabelCount;
    PackConfig cfg;
    float     packVolt;
    float     lowCellVolt;
    float     highCellVolt;
    float     lowestPackVolt;
    float     highestPackVolt;
    int       numFoundModules;
    int       seriesCellCount;   // sum of live modules' cells / parallel strings
    uint32_t  lastValidMs;    // millis() of newest module data in last good pass
    int       Pstring;
    int       batteryID;
    bool      isFaulted;
    bool      balanceInhibit;
};
