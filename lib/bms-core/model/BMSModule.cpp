// =============================================================================
// BMSModule.cpp - generic BMS module data model (see BMSModule.h).
// Lineage: collin80/TeslaBMS (MIT) via SimpBMS. No protocol/transport logic;
// slave drivers write readings here via the pool.
// =============================================================================
#include "BMSModule.h"
#include <string.h>

BMSModule::BMSModule()
{
    memset(cellVolt, 0, sizeof(cellVolt));
    memset(temperatures, 0, sizeof(temperatures));
    moduleVolt    = 0.0f;
    ignoreCell    = 0.0f;
    exists        = false;
    faults        = 0;
    alerts        = 0;
    sensorSel     = 0;
    moduleAddress = 0;
    busIndex      = 0;
    localLabel[0] = '\0';
    balanceMask   = 0;
    numCells      = 0;   // set by the module's slave driver
    numTemps      = 0;
}

// ---------------------------------------------------------------------------
// Setters
// ---------------------------------------------------------------------------
void BMSModule::setAddress(int addr)      { moduleAddress = (uint8_t)addr; }
void BMSModule::setBus(int b)             { busIndex = (uint8_t)b; }
int  BMSModule::getBus() const            { return busIndex; }
void BMSModule::setLocalLabel(const char *s) {
    if (!s) { localLabel[0] = '\0'; return; }
    strncpy(localLabel, s, sizeof(localLabel) - 1);
    localLabel[sizeof(localLabel) - 1] = '\0';
}
const char *BMSModule::getLocalLabel() const { return localLabel; }
void BMSModule::setExists(bool ex)        { exists = ex; }
void BMSModule::setNumCells(int n)        { numCells = (n > 0 && n <= BMS_MAX_CELLS) ? (uint8_t)n : BMS_MAX_CELLS; }
int  BMSModule::getNumCells() const       { return numCells; }
void BMSModule::setNumTemps(int n)        { numTemps = (n > 0 && n <= BMS_MAX_TEMPS) ? (uint8_t)n : BMS_MAX_TEMPS; }
int  BMSModule::getNumTemps() const       { return numTemps; }
void BMSModule::setIgnoreCell(float t)    { ignoreCell = t; }
void BMSModule::settempsensor(int s)      { sensorSel = s; }
void BMSModule::setFaults(uint8_t f)      { faults = f; }
void BMSModule::setAlerts(uint8_t a)      { alerts = a; }
void     BMSModule::setBalanceMask(uint16_t m) { balanceMask = m; }
uint16_t BMSModule::getBalanceMask() const     { return balanceMask; }
void BMSModule::setModuleVoltage(float v) { moduleVolt = v; }

void BMSModule::setCellVoltage(int cell, float v)
{
    if (cell >= 0 && cell < BMS_MAX_CELLS)
        cellVolt[cell] = v;
}

void BMSModule::setTemperature(int idx, float t)
{
    if (idx >= 0 && idx < BMS_MAX_TEMPS)
        temperatures[idx] = t;
}

// ---------------------------------------------------------------------------
// Getters
// ---------------------------------------------------------------------------
int     BMSModule::getAddress()       const { return moduleAddress; }
bool    BMSModule::isExisting()       const { return exists; }
uint8_t BMSModule::getFaults()        const { return faults; }
uint8_t BMSModule::getAlerts()        const { return alerts; }
float   BMSModule::getModuleVoltage() const { return moduleVolt; }

float BMSModule::getCellVoltage(int cell) const
{
    if (cell < 0 || cell >= numCells)
        return 0.0f;
    return cellVolt[cell];
}

float BMSModule::getTemperature(int idx) const
{
    if (idx < 0 || idx >= numTemps)
        return 0.0f;
    return temperatures[idx];
}

float BMSModule::getLowCellV() const
{
    float lo = 9999.0f;
    for (int i = 0; i < numCells; i++)
        if (cellVolt[i] > ignoreCell && cellVolt[i] < lo)
            lo = cellVolt[i];
    return (lo < 9999.0f) ? lo : 0.0f;
}

float BMSModule::getHighCellV() const
{
    float hi = -9999.0f;
    for (int i = 0; i < numCells; i++)
        if (cellVolt[i] > ignoreCell && cellVolt[i] > hi)
            hi = cellVolt[i];
    return (hi > -9999.0f) ? hi : 0.0f;
}

float BMSModule::getAverageV() const
{
    float sum = 0.0f; int cnt = 0;
    for (int i = 0; i < numCells; i++)
        if (cellVolt[i] > ignoreCell) { sum += cellVolt[i]; cnt++; }
    return (cnt > 0) ? sum / cnt : 0.0f;
}

float BMSModule::getLowTemp() const
{
    if (sensorSel == 1)
        return numTemps > 0 ? temperatures[0] : 0.0f;
    if (sensorSel == 2)
        return numTemps > 1 ? temperatures[1] : 0.0f;
    if (numTemps == 0)
        return 0.0f;
    float lo = temperatures[0];
    for (int i = 1; i < numTemps; i++)
        if (temperatures[i] < lo)
            lo = temperatures[i];
    return lo;
}

float BMSModule::getHighTemp() const
{
    if (sensorSel == 1)
        return numTemps > 0 ? temperatures[0] : 0.0f;
    if (sensorSel == 2)
        return numTemps > 1 ? temperatures[1] : 0.0f;
    if (numTemps == 0)
        return 0.0f;
    float hi = temperatures[0];
    for (int i = 1; i < numTemps; i++)
        if (temperatures[i] > hi)
            hi = temperatures[i];
    return hi;
}

float BMSModule::getAvgTemp() const
{
    if (sensorSel == 1)
        return numTemps > 0 ? temperatures[0] : 0.0f;
    if (sensorSel == 2)
        return numTemps > 1 ? temperatures[1] : 0.0f;
    if (numTemps == 0)
        return 0.0f;
    float sum = 0.0f;
    for (int i = 0; i < numTemps; i++)
        sum += temperatures[i];
    return sum / numTemps;
}
