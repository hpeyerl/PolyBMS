#pragma once
// =============================================================================
// BMSModule.h - generic BMS module data model.
//
// A pure data record for one battery module: per-cell voltages, temperatures,
// fault/alert flags, and identity. No protocol or transport logic - slave
// drivers (CanSlaveProtocol / ModuleSource) decode and write into it. Geometry
// is VARIABLE: numCells / numTemps are set per module by its slave driver
// (i3 = 12/2, Mini-E = 12/2, PHEV = 16/4, Tesla = 6/2), sized to the maxima below.
//
// Lineage: the module/pack data model descends from collin80/TeslaBMS (MIT) via
// SimpBMS. No CAN protocol here - see slaves/ for per-dialect decode.
// =============================================================================
#include <stdint.h>

// Array bounds for per-module geometry - a module uses only its first numCells /
// numTemps entries. These are allocation limits the implementor sets (override
// with -DBMS_MAX_CELLS / -DBMS_MAX_TEMPS), not a policy on real pack geometry.
#ifndef BMS_MAX_CELLS
#define BMS_MAX_CELLS  16    // e.g. PHEV 16; i3 / Mini-E 12; Tesla 6
#endif
#ifndef BMS_MAX_TEMPS
#define BMS_MAX_TEMPS  4     // e.g. PHEV 4; i3 / Mini-E / Tesla 2
#endif

class BMSModule
{
public:
    BMSModule();

    // Voltage getters
    float getCellVoltage(int cell)  const;
    float getLowCellV()             const;
    float getHighCellV()            const;
    float getAverageV()             const;
    float getModuleVoltage()        const;

    // Temperature getters
    float getTemperature(int idx)   const;
    float getLowTemp()              const;
    float getHighTemp()             const;
    float getAvgTemp()              const;

    // Fault / alert
    uint8_t getFaults()             const;
    uint8_t getAlerts()             const;

    // Address / bus / existence
    void setAddress(int newAddr);
    int  getAddress() const;
    void setBus(int b);
    int  getBus() const;
    // Human label the SOURCE gives this slave (e.g. "CSC5", "S3"). The source owns
    // the naming so the core/UI stay dialect-agnostic. Empty until a source sets it.
    void        setLocalLabel(const char *s);
    const char *getLocalLabel() const;
    bool isExisting() const;
    void setExists(bool ex);

    // Geometry - set per module by its slave driver
    void setNumCells(int n);
    int  getNumCells() const;
    void setNumTemps(int n);
    int  getNumTemps() const;

    // Direct-write setters (called by slave drivers)
    void setCellVoltage(int cell, float v);
    void setTemperature(int idx, float t);
    void setModuleVoltage(float v);
    void setFaults(uint8_t f);
    void setAlerts(uint8_t a);
    // Per-cell "balancing now" bitmask (bit c = cell c bleeding). Source-set;
    // display only. 0 = not balancing / source has no balance telemetry.
    void     setBalanceMask(uint16_t m);
    uint16_t getBalanceMask() const;

    // Cells below this V are excluded from min/avg
    void setIgnoreCell(float thresh);

    // Temperature sensor selection (0 = avg all, 1 = TS1 only, 2 = TS2 only)
    void settempsensor(int sensor);

private:
    float   cellVolt[BMS_MAX_CELLS];
    float   moduleVolt;
    float   temperatures[BMS_MAX_TEMPS];
    float   ignoreCell;
    bool    exists;
    uint8_t faults;
    uint8_t alerts;
    int     sensorSel;     // 0 = avg, 1 = TS1, 2 = TS2
    uint8_t moduleAddress;
    uint8_t busIndex;      // CAN bus this module is on (0-based)
    char    localLabel[12]; // source-given slave label (e.g. "CSC5"); "" if unset
    uint16_t balanceMask;  // per-cell bleeding flags (display only; 0 if unknown)
    uint8_t numCells;      // active cells (0 until a slave sets geometry)
    uint8_t numTemps;      // active temperature sensors
};
