#pragma once
// =============================================================================
// PackConfig - runtime pack parameters injected by the app.
//
// Keeps the core free of app config (no EEPROMSettings / bms_config.h in
// lib/bms-core). The app maps its persisted settings into this POD and pushes it
// via PackManager::setConfig(). Defaults are sane fallbacks only.
// =============================================================================
struct PackConfig {
    float overV     = 4.20f;   // cell over-voltage fault threshold (V)
    float underV    = 3.00f;   // cell under-voltage fault threshold (V)
    float overT     = 55.0f;   // over-temperature alert (degC)
    float underT    = -20.0f;  // under-temperature alert (degC)
    float socLoV    = 30.0f;   // module volts at 0%  SoC
    float socHiV    = 49.8f;   // module volts at 100% SoC
    int   numSeries = 8;       // modules in series (SoC denominator: packV / numSeries)
};
