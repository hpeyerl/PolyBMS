#pragma once
// =============================================================================
// bms_config.h  - app/board configuration for the PolyBMS firmware.
//
// This is the APP layer: it holds board, slave-protocol (BMW i3 / Mini-E), and
// persistence (EEPROMSettings) specifics. The generic pack engine in
// lib/bms-core carries none of this - runtime parameters are injected into it
// via PackConfig. Default target boards: LilyGo T-CAN485 (classic ESP32) and
// T-2CAN / T-2CAN-FD (ESP32-S3).
//
// Credits / lineage: see CREDITS.md
// =============================================================================

// ---------------------------------------------------------------------------
// Pack topology defaults (overridden at runtime via serial console or WiFi)
// ---------------------------------------------------------------------------
#define BMS_NUM_SERIES           8      // BMW i3 modules in series (typical full pack)
#define BMS_NUM_PARALLEL         1      // Strings in parallel

// ---------------------------------------------------------------------------
// Module address range: BMW i3 CSC supports up to 8 modules (addresses 1-8)
// ---------------------------------------------------------------------------
#define MAX_MODULE_ADDR          8      // BMW i3 max CSC count

// ---------------------------------------------------------------------------
// BMW i3 CSC enumeration / management frames (TX, used by the sendI3* helpers).
// The i3 cell/temp PROTOCOL is the polled 0x080 / 0x100-0x17F scheme - see the
// "BMW i3 CSC CAN IDs" block below + CANManager::processRxFrame. A former
// 0x3D1-0x3D8 "native" scheme was REMOVED: inherited from an upstream fork,
// it matched no real i3 CSC and never worked on hardware.
//   0x0A0  broadcast commands (find unassigned, assign ID, reset)
//   0x0B0  balance reset broadcast
//   0x130  wake frame (Mini-E only; the i3 bus variant polls instead)
// ---------------------------------------------------------------------------
#define BMW_I3_WAKE_ID          0x130
#define BMW_I3_CMD_ID           0x0A0
#define BMW_I3_BAL_RESET_ID     0x0B0
#define BMW_I3_CELLS_PER_MOD    12      // 12 cells per CSC module
#define BMW_I3_MAX_MODS         8       // max 8 CSC per CAN bus (static CSC ID cap)

// ---------------------------------------------------------------------------
// Multi-bus CAN. A CSC is identified by (bus, addr); the pool in lib/bms-core
// allocates a slot per distinct pair, so there is no app-side global-index math.
// MAX_CAN_BUSES is the compile-time bus count, set per board via the build flag
// (-DMAX_CAN_BUSES=N in platformio.ini); default 1. Iterate discovered modules
// with PackManager::getPoolCount() + getModule(), not a geometry product - the
// pool capacity is BMS_MAX_MODULES (lib/bms-core/pool/pool_config.h).
// ---------------------------------------------------------------------------
#ifndef MAX_CAN_BUSES
#define MAX_CAN_BUSES           1
#endif

// ---------------------------------------------------------------------------
// SDO server (CANopen-style) - lets the evj55 dashboard pull cell/pack detail.
// Request-response only; responds on the vehicle bus. See SdoServer.{h,cpp} and
// evj55_contexts/BMS_SDO_CONTEXT.md for the object dictionary.
// ---------------------------------------------------------------------------
#define SDO_NODE_ID             5
#define SDO_SERVER_RX_COB       (0x600 + SDO_NODE_ID)  // 0x605  client -> BMS (request)
#define SDO_SERVER_TX_COB       (0x580 + SDO_NODE_ID)  // 0x585  BMS -> client (response)

// ---------------------------------------------------------------------------
// CAN-based charger/inverter heartbeat detection
// Balancing is paused while a charger or inverter heartbeat is not seen.
// Default ID: 0x305 (LEM CAB300 current sensor / Victron heartbeat)
// ---------------------------------------------------------------------------
#define CHARGER_TIMEOUT_MS          5000
#define DEFAULT_CHARGER_HB_ID       0x305
#define DEFAULT_CAN_INHIBIT         0     // 0 = off at factory defaults

// ---------------------------------------------------------------------------
// WiFi defaults
// ---------------------------------------------------------------------------
// Credentials + OTA password come from src/secrets.h (gitignored) if present,
// else the committed defaults below. Copy secrets.h.template -> secrets.h and
// fill in real values; the #ifndef fallbacks keep the build working without it.
#if __has_include("secrets.h")
  #include "secrets.h"
#endif
#if __has_include(<secrets/secrets.h>)	/* $HOME/.config/secrets, overrides */
  #include <secrets/secrets.h>
#endif
#ifndef STA_SSID
  #define STA_SSID     "PolyBMS"
#endif
#ifndef STA_PASSWORD
  #define STA_PASSWORD     "changeme"   // placeholder - set real value in secrets.h
#endif
#ifndef OTA_HOSTNAME
  #define OTA_HOSTNAME          "polybms"    // ArduinoOTA mDNS name -> polybms.local
#endif
#ifndef OTA_PASSWORD
  #define OTA_PASSWORD          "changeme"   // placeholder - set real value in secrets.h
#endif
#define WIFI_AP_MODE            true

// ---------------------------------------------------------------------------
// CSC variant selection
// ---------------------------------------------------------------------------
// Real variants are a CONTIGUOUS low range [CSC_VARIANT_MIN..CSC_VARIANT_MAX].
// Two high values are reserved sentinels so an unprogrammed byte is never a real
// variant: 0xFE = NONE (deliberate vehicle-only bus), 0xFF = UNSET (blank flash).
// 0x00 is also treated as unset. The renumber-to-contiguous happened at
// EEPROM_VERSION 0x25; settingsMigrate() remaps any pre-0x25 stored values.
#define CSC_VARIANT_MINIE       1       // Mini-E CSC  (0x080 cmd / 0x0A0-0x15F cells / 0x170-0x17F temps)
#define CSC_VARIANT_BMWI3       2       // BMW i3 CSC  (0x080 cmd / 0x100-0x17F; real, confirmed vs SME)
#define CSC_VARIANT_VW_MEB      3       // VW CMU (MEB/MQB): 0x0BA poll, 0x1B0-0x1EE cells, ext-ID temps/balstat
#define CSC_VARIANT_PACIFICA    4       // Chrysler Pacifica PHEV BPCM: RX-only, 12V wake pulse
#define CSC_VARIANT_FIAT500E    5       // Fiat 500e (1st gen) internal CSC bus: UDS/ISO-TP, cells only (scaffold)
#define CSC_VARIANT_MIN         CSC_VARIANT_MINIE      // lowest real variant
#define CSC_VARIANT_MAX         CSC_VARIANT_FIAT500E   // highest real variant
#define CSC_VARIANT_NONE        0xFE    // vehicle-only bus: no CSCs, skip all CSC frame decode
#define CSC_VARIANT_UNSET       0xFF    // blank flash / never configured (normalised to NONE)
// Factory-reset default for every bus is NONE (fail-safe): a fresh flash does no
// CSC polling on ANY bus - vehicle bus included - until a human sets the per-bus
// variant via serial/wifi (busVariant[]). Boards route their seed through this
// one symbol; see board_config.h kBuses[].defaultVariant.
#define DEFAULT_CSC_VARIANT     CSC_VARIANT_NONE

// Single source of truth for "is this a configurable variant" and its label.
// NONE is configurable (deliberate vehicle-only bus); UNSET/0x00/garbage are not.
static inline bool cscVariantValid(uint8_t v) {
    return (v >= CSC_VARIANT_MIN && v <= CSC_VARIANT_MAX) || v == CSC_VARIANT_NONE;
}
static inline const char *cscVariantName(uint8_t v) {
    switch (v) {
        case CSC_VARIANT_MINIE:    return "Mini-E";
        case CSC_VARIANT_BMWI3:    return "BMW i3";
        case CSC_VARIANT_VW_MEB:   return "VW CMU";
        case CSC_VARIANT_PACIFICA: return "Pacifica";
        case CSC_VARIANT_FIAT500E: return "Fiat 500e";
        case CSC_VARIANT_NONE:     return "none";
        default:                   return "unset";
    }
}

// ---------------------------------------------------------------------------
// Mini-E / BMWI3 CSC CAN IDs  (CSC_VARIANT_MINIE / CSC_VARIANT_BMWI3)
//
// Both are POLLED variants: the master sends command frames on 0x080-0x08F
// (MINIE_CMD_BASE), CSCs reply with cell/temp/status frames whose LOW nibble is
// the module address (capped at 8 modules/bus by BMW_I3_MAX_MODS). They share
// the 0x080 command base and the 0x170-0x17F temperature range. Despite the
// family resemblance the two are NOT interchangeable - the cell frame TYPE field
// and the cell ENCODING differ:
//
//   MINIE    : type = (id & 0x0F0) >> 4; cells in type 2..5 (ids 0x120-0x15F),
//              3 cells/frame, value = lo + (hi & 0x3F) * 256 mV (hi < 0x40 gate).
//              Temps 0x170-0x17F: data[0], data[1] each minus 40 degC.
//   BMWI3 : type = (id & 0x1F0) >> 4; cells in type 0x12..0x15 (0x120-0x15F),
//              3 cells/frame, value = little-endian 16-bit raw mV (0 < v < 5000).
//              0x17N (type 0x17) = 4 NTC temps (val-40); 0x16N raw NTC; 0x10N HB.
//
// Because their cell IDs OVERLAP (both 0x120-0x15F) with different encodings, a
// single bus cannot carry both - pick one variant per bus (CANx_VARIANT=n).
// Authoritative decode lives in CANManager::processRxFrame; keep it the source
// of truth and treat this block as a summary.
//
// NOTE: 0x130 is both the BMW i3 (native) wake frame AND, here, a module cells
//       frame. In Mini-E/BMWI3 mode we do NOT send 0x130 as a wake frame.
// ---------------------------------------------------------------------------
#define MINIE_CELL_BASE         0x0A0   // Mini-E: lowest cell frame ID
#define BMWI3_CELL_BASE      0x100   // BMWI3: lowest cell frame ID
#define MINIE_CELL_MAX          0x15F   // Mini-E: highest cell frame ID
#define BMWI3_FRAME_MAX      0x1FF   // BMWI3: covers 0x100-0x1FF (cells/temp/status)
#define MINIE_TEMP_BASE         0x170   // Mini-E temperature frames
#define MINIE_TEMP_MAX          0x17F
#define MINIE_CMD_BASE          0x080   // TX command base (both variants)
#define MINIE_CELLS_PER_MOD     12      // 12 cells per module, 3 per sub-frame

// ---------------------------------------------------------------------------
// VW CMU (MEB / MQB e-Golf, GTE) CAN protocol  (CSC_VARIANT_VW_MEB)
// Decoders live in VWProtocol.h (pure functions). Ported from Tom de Bree's
// VWBMSV2 (Simp ECO Engineering, MIT (c)2019; https://github.com/Tom-evnut/VW-bms
// commit 4a6a5b9) via robertwa1974/M5Dial-BMS. Bus 500 kbit/s (= TWAI default).
//
// Poll:   two STANDARD frames on 0x0BA 1 ms apart (00.. and 45 01 28 00 00 00 00 30).
// Cells:  STANDARD 0x1B0-0x1EE. The ID encodes module AND sub-frame:
//           modules 1-9  : 0x1B0 + 4*(m-1)  + sub, sub 0..3 -> up to 13 cells
//           modules 10-16: 0x1D4 + 4*(m-10) + sub, sub 0..2 -> up to 12 cells
//         4 cells/sub-frame, 12-bit nibble-packed, mV = raw + 1000.
// Temps:  EXTENDED - type 1 0x1A555401-3F, type 2 (MEB) 0x1A5555F0-FE.
// Balstat:EXTENDED (MEB) 0x16A95471-7F (per-cell bleed flags, read-only here).
// NOTE: polybms wires decode + poll + temps + balstat readback. VW *active*
//       balancing (balance-command TX + duty-cycle state machine) is NOT wired
//       yet - polybms has no auto-balancer; the builders stay in VWProtocol.h.
// Unconfirmed on the bench here; see README.
// ---------------------------------------------------------------------------
#define VW_POLL_ID              0x0BA   // TX: broadcast poll (standard ID)
#define VW_CELL_ID_MIN          0x1B0   // RX: first cell frame (module 1, sub 0)
#define VW_CELL_ID_MAX          0x1EE   // RX: last cell frame (module 16, sub 2)
#define VW_TEMP1_ID_MIN         0x1A555401UL  // RX ext: type 1 temperatures
#define VW_TEMP1_ID_MAX         0x1A55543FUL
#define VW_TEMP2_ID_MIN         0x1A5555F0UL  // RX ext: type 2 (MEB) temperatures
#define VW_TEMP2_ID_MAX         0x1A5555FEUL
#define VW_BALSTAT_ID_MIN       0x16A95471UL  // RX ext: MEB balance status
#define VW_BALSTAT_ID_MAX       0x16A9547FUL
#define VW_MAX_MODS             16      // modules addressable by the cell-ID table
#define VW_MAX_BAL_MODS         12      // modules with a balance-command ID pair
#define VW_STD_MODS             9       // modules 1-9 have sub-frame 3 (cell 13)
#define VW_CELLS_PER_MOD        13      // max cells per module (modules 1-9)
#define VW_TEMPS_PER_MOD        3       // type 1 carries T0..T2
#define VW_POLL_INTERVAL_MS     500     // reference main-loop period (VWBMSV2.ino:758)
#define VW_BAL_TICK_MS          500     // balance state-machine tick (same loop)
#define VW_TIMEOUT_MS           3000    // module offline after this long without cell frames
#define VW_TEMP_INVALID         -100.0f // sensor absent (below IgnoreTempThresh default -70)
// Balancing vs. protection (deviation from the reference - see VWProtocol.h).
// Used only by the balance helpers in VWProtocol.h (not yet wired into TX).
#define VW_SETTLE_MS            1000    // after a stop, readings count as un-bled after this
#define VW_SNAP_MAX_AGE_MS      3000    // un-bled snapshot trusted for OV checks for this long
#define VW_BLEED_OV_MARGIN      0.05f   // V: bleeding cells read low by up to this (bench-check)

// ---------------------------------------------------------------------------
// Chrysler Pacifica PHEV BPCM  (CSC_VARIANT_PACIFICA)
// Decoders in PacificaProtocol.h. The BPCM is the pack's own BMS: once woken by
// a 12 V pulse on its wake pin it broadcasts on its own and balances internally
// (no balance commands). Frame map from Slyd's bench DBC (diyelectriccar.com
// thread 211649, 2023 pack) - UNCONFIRMED on other pack years.
//   0x487 + 4*(m-1) + sub   cells, module m 1..6, sub 0..3, 4 cells each (BE, mV)
//   0x4A0 / 0x4A1           temps, 2 per module (modules 1-3 / 4-6), byte - 40
//   0x307                   coolant outlet (byte 0) / inlet (byte 1), byte - 40
//   0x150                   HVIL status bits + 11-bit field (pack V or SOC?)
// Wake: PIN_PAC_WAKE drives an EXTERNAL high-side switch that pulses 12 V onto
// BPCM connector pin 9.
// ---------------------------------------------------------------------------
#define PAC_MAX_MODS            6
#define PAC_CELLS_PER_MOD       16
#define PAC_TEMPS_PER_MOD       2
#define PAC_CELL_ID_MIN         0x487
#define PAC_CELL_ID_MAX         0x49E
#define PAC_TEMP_ID_A           0x4A0   // modules 1-3
#define PAC_TEMP_ID_B           0x4A1   // modules 4-6
#define PAC_COOLANT_ID          0x307
#define PAC_STATUS_ID           0x150
#define PAC_TIMEOUT_MS          3000    // module offline after this long without cell frames
#define PAC_TEMP_INVALID        -100.0f // sensor not yet reported
#ifndef PIN_PAC_WAKE
  #define PIN_PAC_WAKE          -1      // -1 = no wake GPIO wired (board override in build flags)
#endif
#define PAC_WAKE_ACTIVE         HIGH    // level that turns the external switch on
#define PAC_WAKE_PULSE_MS       200     // one pulse wakes (per Slyd) - length unconfirmed

// ---------------------------------------------------------------------------
// Fiat 500e (1st gen) internal CSC bus  (CSC_VARIANT_FIAT500E)
// Decoders + ISO-TP reassembler in Fiat500eProtocol.h (pure). SCAFFOLD: cells
// only - temperature and balance bytes are not yet identified (see that header's
// TODOs). Clean reimplementation from the wire protocol Peterson (github
// peperast) reverse-engineered; 500 kbit/s STANDARD IDs. The pack's SECOND CAN
// bus (external EVCU: extended 0xNNNNA046, pack-level only) is the stock
// BMS->vehicle link and is NOT used by PolyBMS.
//   CSCs 0x11,0x13..0x21 (odd): module = (id-0x11)/2, 9 modules {12,10,10,10,10,
//   10,11,12,12} = 97 cells. UDS/ISO-TP; a completed 0x71 0x07 message carries
//   cells from byte 13, 14-bit big-endian, mV = raw*0.38149 + 18.2 (provisional).
// ---------------------------------------------------------------------------
#define FIAT_CSC_ID_MIN         0x11
#define FIAT_CSC_ID_MAX         0x21
#define FIAT_MAX_MODS           9
#define FIAT_MAX_CELLS_PER_MOD  12      // largest per-CSC cell count (modules 0, 7, 8)
#define FIAT_TOTAL_CELLS        97
#define FIAT_ISOTP_MAX          64      // reassembly buffer (largest observed message < 40 B)
#define FIAT_CELL_SIG0          0x71    // completed-message signature byte 0 (UDS positive resp)
#define FIAT_CELL_SIG1          0x07    // signature byte 1 (the cell routine)
#define FIAT_CELL_DATA_OFFSET   13      // byte where packed cell data begins
#define FIAT_CELL_BITS          14      // bits per cell, big-endian
#define FIAT_CELL_SCALE         0.38149f // mV per LSB (PROVISIONAL - retune per build)
#define FIAT_CELL_OFFSET        18.2f    // mV offset (PROVISIONAL - retune per build)
#define FIAT_TEMPS_PER_MOD      2       // reserved; temperatures not yet identified
#define FIAT_TIMEOUT_MS         3000    // module offline after this long without cell frames
#define FIAT_TEMP_INVALID       -100.0f // sensor not yet reported / unknown

// ---------------------------------------------------------------------------
// NVS / settings version.  Bump whenever EEPROMSettings layout OR the stored
// MEANING of a field changes. On boot loadSettings() dispatches on the stored
// version: current+checksum-ok -> use as-is; older-but-known -> settingsMigrate()
// upgrades it in place; blank/unknown/bad-checksum -> factory defaults (logged).
// When you bump this, add a migration step in settingsMigrate() (main.cpp).
// ---------------------------------------------------------------------------
#define EEPROM_VERSION          0x25    // bumped: CSC variant renumber (contiguous + 0xFE NONE)
#define EEPROM_PAGE             0

// ---------------------------------------------------------------------------
// Cell voltage / temperature defaults
// ---------------------------------------------------------------------------
#define DEFAULT_OVER_V          4.20f
#define DEFAULT_UNDER_V         3.00f
#define DEFAULT_OVER_T          55.0f
#define DEFAULT_UNDER_T        -20.0f
#define DEFAULT_CHARGE_T        45.0f
#define DEFAULT_DIS_T          -20.0f
#define DEFAULT_BALANCE_V       4.10f
#define DEFAULT_BALANCE_HYST    0.02f
#define DEFAULT_IGNORE_VOLT     0.0f    // BMW i3 cells: no unpopulated cells, set 0
#define DEFAULT_IGNORE_TEMP     0
#define DEFAULT_IGNORE_TEMP_THRESH  -70.0f

// BMW i3 SoC calibration (per-module voltage range)
// Typical i3 cell: 2.5V (empty) to 4.15V (full), 12 cells per module
// Per-module range: 30.0V - 49.8V
#define DEFAULT_NUM_CELLS       12
#define DEFAULT_SOC_LO          30.0f   // V per module at 0%  SoC
#define DEFAULT_SOC_HI          49.8f   // V per module at 100% SoC

// ---------------------------------------------------------------------------
// Serial port
// ---------------------------------------------------------------------------
#include <Arduino.h>
#define SERIALCONSOLE   Serial   // USB via CH9102

// ---------------------------------------------------------------------------
// EEPROMSettings struct
// Stored in ESP32 NVS via arduino-esp32 EEPROM emulation.
// ---------------------------------------------------------------------------
#include <EEPROM.h>
typedef struct {
    uint8_t  version;
    uint8_t  checksum;
    uint32_t canSpeed;
    uint8_t  batteryID;
    uint8_t  logLevel;
    float    OverVSetpoint;
    float    UnderVSetpoint;
    float    OverTSetpoint;
    float    UnderTSetpoint;
    float    ChargeTSetpoint;
    float    DisTSetpoint;
    uint8_t  IgnoreTemp;
    float    IgnoreVolt;
    float    balanceVoltage;
    float    balanceHyst;
    float    IgnoreTempThresh;
    uint8_t  wifiEnabled;
    uint8_t  balancingEnabled;
    char     wifiSSID[32];
    char     wifiPass[32];
    uint8_t  wifiMode;     // 0=AP, 1=STA
    uint8_t  numCells;       // cells per module (always 12 for BMW i3)
    uint8_t  numSeries;      // modules in series
    uint8_t  numParallel;    // strings in parallel
    float    socLo;          // V per module at 0% SoC
    float    socHi;          // V per module at 100% SoC
    // CAN-based charger inhibit
    uint8_t  canInhibitEnabled;
    uint32_t chargerHeartbeatID;
    uint8_t  batteryID_u8;   // redundant field kept for struct padding alignment
    // Per-bus CSC protocol; values are the CSC_VARIANT_* symbols (1=Mini-E,
    // 2=BMW i3, 3=VW, 4=Pacifica, 0xFE=none). busVariant[0] sits where the old
    // scalar CSCvariant was. vehicleBus = index of the bus that carries vehicle-
    // facing traffic (Victron/SimpBMS summary TX, SDO, charger HB).
    uint8_t  busVariant[MAX_CAN_BUSES];
    uint8_t  vehicleBus;
} EEPROMSettings;

// ---------------------------------------------------------------------------
// settingsSave()
// Always call this instead of raw EEPROM.put()+commit().
// Updates the XOR checksum before writing so loadSettings() can detect
// corruption or partial writes on the next boot.
// ---------------------------------------------------------------------------
inline uint8_t settingsComputeChecksum(const EEPROMSettings &s)
{
    const uint8_t *p    = reinterpret_cast<const uint8_t *>(&s);
    const uint8_t *end  = p + sizeof(EEPROMSettings);
    const uint8_t *skip = reinterpret_cast<const uint8_t *>(&s.checksum);
    uint8_t xorSum = 0;
    for (; p < end; ++p) { if (p != skip) xorSum ^= *p; }
    return xorSum;
}
inline void settingsSave(EEPROMSettings &s)
{
    s.checksum = settingsComputeChecksum(s);
    EEPROM.put(EEPROM_PAGE, s);
    EEPROM.commit();
}
