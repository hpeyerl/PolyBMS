// =============================================================================
// main.cpp - PolyBMS headless app (CAN + WiFi/web + serial console).
//
// Board-agnostic: no display, no board-specific GPIO here. Board bring-up and
// the status LED live in board_hal.cpp; CAN pins/transports come from
// board_config.h kBuses[]. Selected per board via -DBOARD_* in platformio.ini.
//
// SoC is derived from pack voltage on demand (not coulomb-counted), so there is
// nothing to persist across resets.
//
// Credits / lineage: see CREDITS.md
// =============================================================================

#include <Arduino.h>
#include <EEPROM.h>
#include <Preferences.h>
#include <esp_system.h>   // esp_reset_reason()
#include "pin_config.h"
#include "bms_config.h"
#include "board_config.h"
#include "board_hal.h"
#include "pool/PackManager.h"
#include "CanI3Source.h"
#include "CanVwSource.h"
#include "CanPacificaSource.h"
#include "CanFiat500eSource.h"
#if defined(HAS_TESLA_SERIAL)
#include "TeslaSerialSource.h"
#endif
#include "SerialConsole.h"
#include "Logger.h"
#include "CANManager.h"
#include "WiFiManager.h"
#if defined(HAS_DISPLAY)
#include "display/M5DialDisplay.h"
#endif

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
PackManager      bms;
SerialConsole    console;
EEPROMSettings   settings;
CANManager       can;
WiFiManager      wifi;
CanI3Source      i3src(can);   // BMW i3 / Mini-E CAN acquisition -> fills the bms pool
CanVwSource      vwsrc(can);   // VW CMU (MEB/MQB) CAN acquisition -> same pool
CanPacificaSource pacsrc(can); // Chrysler Pacifica BPCM CAN acquisition -> same pool
CanFiat500eSource fiatsrc(can);// Fiat 500e CSC CAN acquisition -> same pool (scaffold)
#if defined(HAS_TESLA_SERIAL)
TeslaSerialSource teslasrc(TESLA_UART, TESLA_RX_PIN, TESLA_TX_PIN,
                           TESLA_BAUD, TESLA_SOURCE_ID); // Tesla CMU UART -> same pool
#endif
#if defined(HAS_DISPLAY)
M5DialDisplay    display;      // on-board LVGL UI (display-bearing boards only)
#endif

// Status strings populated by PackManager, read by WiFiManager
extern String bms_status;
extern String bms_modules_text;

// ---------------------------------------------------------------------------
// Timing
// ---------------------------------------------------------------------------
#define BMS_READ_INTERVAL_MS    1000
#define CAN_SEND_INTERVAL_MS    1000
#define LED_UPDATE_MS            500
#define CAN_LIVENESS_TIMEOUT_MS 20000  // self-restart if CAN RX silent this long while running

#ifndef GIT_REV                        // normally injected by scripts/git_rev.py
#define GIT_REV "unknown"
#endif

static uint32_t lastBmsRead   = 0;
static uint32_t lastCANSend   = 0;
static uint32_t lastLEDUpdate = 0;

// ---------------------------------------------------------------------------
// Forward declarations
// ---------------------------------------------------------------------------
void loadSettings();
void applySettings();

// ---------------------------------------------------------------------------
// Helpers exposed to SerialConsole
// ---------------------------------------------------------------------------
void stopWifiAndCan()
{
    if (can.isRunning())
        can.end();
    if (wifi.isRunning())
        wifi.end();
}

void setCANEnabled(bool en)
{
    if (en  && !can.isRunning())
        can.begin();
    if (!en &&  can.isRunning())
        can.end();
}

// ---------------------------------------------------------------------------
// Fault log / boot diagnostics  (NVS breadcrumb + reset-reason reporting)
//
// The BMS has no watchdog that reboots a wedged firmware, so when it DOES
// self-restart (the CAN liveness watchdog in loop()) we leave a breadcrumb in
// NVS and print why we last reset at boot. esp_reset_reason() covers panic /
// brownout / hardware-WDT / power-on automatically; the NVS note additionally
// captures our own intentional restarts and survives the reboot AND a later
// power cycle, so it's readable whenever a console is finally attached.
// Namespace "faultlog" is separate from the EEPROM/settings NVS namespace.
// ---------------------------------------------------------------------------
static Preferences faultLog;

static const char *resetReasonStr(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "power-on / hard reset";
        case ESP_RST_EXT:       return "external pin reset";
        case ESP_RST_SW:        return "software restart";
        case ESP_RST_PANIC:     return "panic / exception";
        case ESP_RST_INT_WDT:   return "interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "task watchdog";
        case ESP_RST_WDT:       return "other watchdog";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
        case ESP_RST_SDIO:      return "SDIO reset";
        default:                return "unknown";
    }
}

// Report why we last reset, plus any breadcrumb from a prior self-restart.
static void logBootReason()
{
    Logger::console("Reset reason: %s", resetReasonStr(esp_reset_reason()));

    faultLog.begin("faultlog", true);           // read-only
    String   last = faultLog.getString("reason", "");
    uint32_t cnt  = faultLog.getUInt("count", 0);
    faultLog.end();

    if (last.length())
        Logger::console("Last self-restart: \"%s\"  (self-restart count = %u)",
                        last.c_str(), (unsigned)cnt);
}

// Record why we are self-restarting, then reboot. Called by the liveness
// watchdog; also available for any future auto-recovery path.
static void faultRestart(const char *reason)
{
    Logger::console("*** SELF-RESTART: %s ***", reason);
    faultLog.begin("faultlog", false);          // read-write
    faultLog.putString("reason", reason);
    faultLog.putUInt("count", faultLog.getUInt("count", 0) + 1);
    faultLog.end();
    delay(100);                                 // let the log line flush
    ESP.restart();
}

// =============================================================================
// setup()
// =============================================================================
void setup()
{
    // Give the RTOS scheduler and WDT time to initialise before we do anything.
    // Without this, early GPIO activity can starve the idle task and trip the
    // Task WDT before Serial is even open (seen as TG1WDT_SYS_RESET boot loop).
    //delay(200);

    // Board-specific peripheral bring-up (power rails, transceiver enables,
    // contactor/interlock GPIOs, status LED). Defined per board in board_hal.cpp.
    boardInit();

    // USB serial console (CH9102 bridge - no native USB CDC, skip !Serial wait)
    Serial.begin(115200);
    delay(500);   // let the USB-UART bridge enumerate on the host before printing
    Logger::console("PolyBMS %s booting...  (built %s %s)",
                    GIT_REV, __DATE__, __TIME__);
    logBootReason();   // why did we last reset + any self-restart breadcrumb

    // NVS / EEPROM settings
    EEPROM.begin(sizeof(EEPROMSettings));
    loadSettings();
    applySettings();

    // On-board display frontend (M5 Dial etc.); no-op build on headless boards.
#if defined(HAS_DISPLAY)
    if (display.begin())
        display.showStartup("Booting...");
#endif

    // WiFi (if enabled at boot)
    if (settings.wifiEnabled) {
        Logger::console("Starting WiFi (%s)...", settings.wifiMode == 1 ? "STA" : "AP");
        wifi.begin();
        Logger::console("WiFi %s: SSID=%s  http://%s",
                        settings.wifiMode == 1 ? "STA" : "AP",
                        settings.wifiSSID, wifi.getIP().c_str());
    } else {
        Logger::console("WiFi disabled. Enable with WIFI=1 then reboot.");
    }

    // CAN - starts each configured bus (see board_config.h kBuses[]) + RX task
    if (can.begin()) {
        Logger::console("CAN ready");
    } else {
        Logger::console("CAN FAILED - check board_config kBuses[] and board power");
    }

    // Bind the CAN acquisition sources to the module pool. Each services only
    // the buses whose variant matches, so they coexist on a multi-bus board.
    i3src.begin(bms);
    vwsrc.begin(bms);
    pacsrc.begin(bms);
    fiatsrc.begin(bms);

    // Pacifica BPCM wake: if any bus is set to Pacifica, pulse the external 12 V
    // switch once so the pack's own BMS starts broadcasting (no-op if no wake GPIO).
    for (int b = 0; b < kNumBuses; b++)
        if (settings.busVariant[b] == CSC_VARIANT_PACIFICA) { can.pacificaWake(); break; }

#if defined(HAS_TESLA_SERIAL)
    // Tesla CMU UART source (enumerates the chain; no-op if nothing wired).
    teslasrc.begin(bms);
#endif

#if defined(HAS_DISPLAY)
    display.markDirty();
#endif

    Logger::console("Boot complete. Press H for menu.");
}

// =============================================================================
// loop()  - runs on Core 1 (Arduino default)
// =============================================================================
void loop()
{
    uint32_t now = millis();

    // --- CAN liveness watchdog ---
    // Nothing else reboots a wedged firmware. If the CAN RX task had been
    // receiving and then goes silent while the driver still claims to be
    // running, the bus/driver has wedged (e.g. the bus-off recovery race in
    // CANManager) -- self-restart to recover. Disarmed until the first frame is
    // seen (lastRx==0), so an idle bus / disconnected pack never reboot-loops.
    if (can.isRunning()) {
        // Elapsed-since-last-RX is computed inside CANManager (can't underflow the
        // cross-core timestamp); 0 = never seen (disarmed) or a frame just arrived.
        uint32_t silentMs = can.getMsSinceLastRx();
        if (silentMs > CAN_LIVENESS_TIMEOUT_MS) {
            static char reason[64];
            snprintf(reason, sizeof(reason), "CAN RX silent %lus while running",
                     (unsigned long)(silentMs / 1000));
            faultRestart(reason);
        }
    }

    // --- Balance inhibit: CAN charger heartbeat (if enabled) ---
    bool canInhibit = (settings.canInhibitEnabled &&
                       can.isRunning() &&
                       !can.getChargerActive());
    bms.setBalanceInhibit(canInhibit);

    // --- Acquire from sources, then aggregate the pool ---
    if (now - lastBmsRead >= BMS_READ_INTERVAL_MS) {
        lastBmsRead = now;
        i3src.service();      // publish BMW i3 / Mini-E CAN readings into the pool
        vwsrc.service();      // publish VW CMU readings (VW buses only)
        pacsrc.service();     // publish Pacifica BPCM readings (Pacifica buses only)
        fiatsrc.service();    // publish Fiat 500e CSC readings (Fiat buses only)
#if defined(HAS_TESLA_SERIAL)
        teslasrc.service();   // publish Tesla CMU readings into the same pool
#endif
        bms.recomputePack();  // aggregate pack V / SoC / faults / status

        if (Logger::isDebug()) {
            Logger::debug("%s", bms_status.c_str());
        }
    }

    // --- SimpBMS CAN TX ---
    if (can.isRunning() && (now - lastCANSend >= CAN_SEND_INTERVAL_MS)) {
        lastCANSend = now;
        can.sendBatterySummary();
    }

    if (can.isRunning()) {
        // --- Per-bus CSC command sequencer. Each CSC bus is polled according to
        //     its own variant and cadence (Mini-E ~2ms, BMWI3 ~24ms). ---
        static uint32_t lastMiniECmd[MAX_CAN_BUSES] = {0};
        static bool     bmwReadyToTx[MAX_CAN_BUSES] = {false};
        static uint32_t lastBMWCmd[MAX_CAN_BUSES]   = {0};
        static uint32_t lastWake[MAX_CAN_BUSES]     = {0};
        static uint32_t lastVWPoll[MAX_CAN_BUSES]   = {0};
        for (int b = 0; b < kNumBuses; b++) {
            uint8_t v = settings.busVariant[b];
            if (v == CSC_VARIANT_MINIE) {
                // Mini-E: one frame per call cycling through 12 messages, ~2ms cadence
                if (now - lastMiniECmd[b] >= 2) {
                    lastMiniECmd[b] = now;
                    can.sendMiniECommand(b);
                }
            } else if (v == CSC_VARIANT_BMWI3) {
                // Keep a 0x130 wake going at 1 Hz so CSCs that power up (or drop and
                // return) get re-woken without a reboot. Poll at 24ms only while a
                // module has been heard in the last 3s; fall back to wake-only when
                // the bus goes quiet so we never hammer an empty/unstable bus.
                if (now - lastWake[b] >= 1000) {
                    lastWake[b] = now;
                    can.sendI3WakeFrame(b);
                }
                uint32_t newest = 0;
                for (int m = 1; m < I3_MAX_MODS; m++) {
                    uint32_t ls = can.getI3LastSeen(b, m);
                    if (ls > newest)
                        newest = ls;
                }
                bool heard = (newest != 0) && (now - newest < 3000);
                if (heard && !bmwReadyToTx[b])
                    lastBMWCmd[b] = now;  // start timer on re-arm
                bmwReadyToTx[b] = heard;
                if (bmwReadyToTx[b] && now - lastBMWCmd[b] >= 24) {
                    lastBMWCmd[b] = now;
                    can.sendBMWI3Command(b);
                }
            } else if (v == CSC_VARIANT_VW_MEB) {
                // VW CMU: broadcast the two-frame 0x0BA poll every VW_POLL_INTERVAL_MS.
                if (now - lastVWPoll[b] >= VW_POLL_INTERVAL_MS) {
                    lastVWPoll[b] = now;
                    can.sendVWPoll(b);
                }
            }
            // CSC_VARIANT_PACIFICA: RX-only, no periodic TX (woken once at boot).
        }
    }

    // --- Status indicator (board LED, no-op on boards without one) ---
    if (now - lastLEDUpdate >= LED_UPDATE_MS) {
        lastLEDUpdate = now;
        BoardStatus st = bms.isFaultedState()     ? BoardStatus::Fault
                       : bms.getNumModules() == 0 ? BoardStatus::NoModules
                       : bms.getBalanceInhibit()  ? BoardStatus::BalanceInhibit
                       :                            BoardStatus::Ok;
        boardSetStatus(st);
    }

    // --- Serial console ---
    console.loop();

    // --- WiFi housekeeping (AsyncWebServer is event-driven, loop is a no-op) ---
    if (wifi.isRunning())
        wifi.loop();

    // --- On-board display frontend (M5 Dial etc.) ---
#if defined(HAS_DISPLAY)
    display.tick();
#endif
}

// =============================================================================
// writeDefaults  –  populate settings with safe defaults, write to NVS
// =============================================================================
static void writeDefaults()
{
    memset(&settings, 0, sizeof(settings));
    settings.version            = EEPROM_VERSION;
    settings.canSpeed           = CAN_BAUD_RATE;
    settings.batteryID          = 1;
    settings.logLevel           = Logger::Info;
    settings.OverVSetpoint      = DEFAULT_OVER_V;
    settings.UnderVSetpoint     = DEFAULT_UNDER_V;
    settings.OverTSetpoint      = DEFAULT_OVER_T;
    settings.UnderTSetpoint     = DEFAULT_UNDER_T;
    settings.ChargeTSetpoint    = DEFAULT_CHARGE_T;
    settings.DisTSetpoint       = DEFAULT_DIS_T;
    settings.IgnoreTemp         = DEFAULT_IGNORE_TEMP;
    settings.IgnoreVolt         = DEFAULT_IGNORE_VOLT;
    settings.IgnoreTempThresh   = DEFAULT_IGNORE_TEMP_THRESH;
    settings.balanceVoltage     = DEFAULT_BALANCE_V;
    settings.balanceHyst        = DEFAULT_BALANCE_HYST;
    settings.wifiEnabled        = 0;
    settings.wifiMode           = 0;  // AP mode by default
    settings.balancingEnabled   = 0;
    strncpy(settings.wifiSSID, STA_SSID, 31);
    strncpy(settings.wifiPass,  STA_PASSWORD, 31);
    settings.numCells           = DEFAULT_NUM_CELLS;
    settings.numSeries          = BMS_NUM_SERIES;
    settings.numParallel        = BMS_NUM_PARALLEL;
    settings.socLo              = DEFAULT_SOC_LO;
    settings.socHi              = DEFAULT_SOC_HI;
    settings.canInhibitEnabled  = DEFAULT_CAN_INHIBIT;
    settings.chargerHeartbeatID = DEFAULT_CHARGER_HB_ID;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        settings.busVariant[b] = (b < kNumBuses) ? kBuses[b].defaultVariant : DEFAULT_CSC_VARIANT;
    settings.vehicleBus         = kDefaultVehicleBus;
    settings.checksum           = settingsComputeChecksum(settings);
    settingsSave(settings);
    Logger::console("Defaults written to NVS. Checksum=0x%02X", settings.checksum);
}

// =============================================================================
// sanitizeSettings
// Clamp/fix any values that could cause undefined behaviour even if the
// checksum passed (guards against old images with a stale-but-matching XOR).
// =============================================================================
static void sanitizeSettings()
{
    // Boolean flags must be 0 or 1 – a garbage byte of e.g. 0xA5 would
    // enable WiFi / balancing unexpectedly and could trip the WDT.
    settings.wifiEnabled      = settings.wifiEnabled      ? 1 : 0;
    settings.wifiMode         = settings.wifiMode <= 1    ? settings.wifiMode : 0;
    settings.balancingEnabled = settings.balancingEnabled ? 1 : 0;
    settings.canInhibitEnabled = settings.canInhibitEnabled ? 1 : 0;
    settings.IgnoreTemp       = settings.IgnoreTemp       ? 1 : 0;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (!cscVariantValid(settings.busVariant[b]))
            settings.busVariant[b] = DEFAULT_CSC_VARIANT;   // 0x00/0xFF/garbage -> NONE
    if (settings.vehicleBus >= MAX_CAN_BUSES)
        settings.vehicleBus = 0;

    // Parallel strings must be at least 1 to avoid divide-by-zero
    if (settings.numParallel == 0)
        settings.numParallel = BMS_NUM_PARALLEL;
    if (settings.numSeries   == 0)
        settings.numSeries   = BMS_NUM_SERIES;
    if (settings.numCells    == 0)
        settings.numCells    = DEFAULT_NUM_CELLS;

    // Voltage setpoints: reject obviously nonsensical values
    if (settings.OverVSetpoint  < 3.0f || settings.OverVSetpoint  > 4.5f)
        settings.OverVSetpoint  = DEFAULT_OVER_V;
    if (settings.UnderVSetpoint < 2.0f || settings.UnderVSetpoint > 4.0f)
        settings.UnderVSetpoint = DEFAULT_UNDER_V;
    if (settings.balanceVoltage < 3.0f || settings.balanceVoltage > 4.5f)
        settings.balanceVoltage = DEFAULT_BALANCE_V;

    // Null-terminate SSID/pass in case of partial write
    settings.wifiSSID[31] = '\0';
    settings.wifiPass[31] = '\0';
}

// =============================================================================
// settingsMigrate  –  upgrade an older (but intact) NVS image in place.
//
// Called by loadSettings() ONLY when the stored checksum is valid but the stored
// version is older than EEPROM_VERSION. Applies one transform per version step
// so a board several versions behind walks forward. Returns true and persists
// (version + checksum bumped) if it reached EEPROM_VERSION, false if it hit a
// version it does not know how to migrate (caller then falls back to defaults).
//
// The literals below are HISTORICAL version numbers and old field encodings:
// they are frozen constants, not EEPROM_VERSION, and must never be "fixed" to
// track it. When you bump EEPROM_VERSION, append a new step here.
// =============================================================================
static bool settingsMigrate(uint8_t fromVersion)
{
    uint8_t v = fromVersion;

    // 0x24 -> 0x25: CSC variants renumbered to a contiguous low range with a
    // high NONE sentinel. Old scheme: 1=MiniE 2=i3 3=none 4=VW 5=Pacifica.
    // New scheme: 1=MiniE 2=i3 3=VW 4=Pacifica 0xFE=none.
    if (v == 0x24) {
        for (int b = 0; b < MAX_CAN_BUSES; b++) {
            switch (settings.busVariant[b]) {
                case 1:  settings.busVariant[b] = CSC_VARIANT_MINIE;    break; // unchanged
                case 2:  settings.busVariant[b] = CSC_VARIANT_BMWI3;    break; // unchanged
                case 3:  settings.busVariant[b] = CSC_VARIANT_NONE;     break; // old none
                case 4:  settings.busVariant[b] = CSC_VARIANT_VW_MEB;       break; // old VW
                case 5:  settings.busVariant[b] = CSC_VARIANT_PACIFICA; break; // old Pacifica
                default: settings.busVariant[b] = CSC_VARIANT_NONE;     break;
            }
        }
        v = 0x25;
    }

    // if (v == 0x25) { ...transform...; v = 0x26; }   <- next step goes here

    if (v != EEPROM_VERSION)
        return false;  // reached a version we cannot upgrade past

    settings.version  = EEPROM_VERSION;
    settings.checksum = settingsComputeChecksum(settings);
    settingsSave(settings);
    return true;
}

// =============================================================================
// loadSettings
// =============================================================================
void loadSettings()
{
    EEPROM.get(EEPROM_PAGE, settings);

    uint8_t storedVer        = settings.version;
    uint8_t expectedChecksum = settingsComputeChecksum(settings);
    bool    checksumOk       = (settings.checksum == expectedChecksum);

    if (storedVer == EEPROM_VERSION && checksumOk) {
        Logger::console("Settings OK (v0x%02X cksum=0x%02X). OV=%.2fV UV=%.2fV WiFi=%d CanInh=%d",
                        settings.version, settings.checksum,
                        settings.OverVSetpoint, settings.UnderVSetpoint,
                        settings.wifiEnabled, settings.canInhibitEnabled);
    } else if (storedVer == CSC_VARIANT_UNSET || storedVer == 0x00) {
        // 0xFF = never written; 0x00 = zeroed region. Both are "no settings yet".
        Logger::console("NVS blank (v0x%02X): writing defaults.", storedVer);
        writeDefaults();
    } else if (storedVer == EEPROM_VERSION && !checksumOk) {
        Logger::console("NVS checksum bad (v0x%02X cksum=0x%02X want 0x%02X): writing defaults.",
                        storedVer, settings.checksum, expectedChecksum);
        writeDefaults();
    } else if (checksumOk && settingsMigrate(storedVer)) {
        Logger::console("NVS migrated v0x%02X -> v0x%02X (cksum=0x%02X).",
                        storedVer, EEPROM_VERSION, settings.checksum);
    } else {
        Logger::console("NVS unmigratable (v0x%02X want 0x%02X cksumOk=%d): writing defaults.",
                        storedVer, EEPROM_VERSION, (int)checksumOk);
        writeDefaults();
    }

    // Always sanitize after load – catches corruption that slipped past the
    // checksum (e.g. old firmware with same XOR by coincidence).
    sanitizeSettings();
}

// =============================================================================
// applySettings
// =============================================================================
void applySettings()
{
    Logger::setLoglevel((Logger::LogLevel)settings.logLevel);
    bms.setBatteryID(settings.batteryID);
    bms.setPstrings(settings.numParallel > 0 ? settings.numParallel : BMS_NUM_PARALLEL);
    bms.setSensors(settings.IgnoreTemp, settings.IgnoreVolt);

    // Push runtime pack parameters into the core (keeps PackManager free of
    // EEPROMSettings). Re-call applySettings() after any of these change.
    PackConfig pc;
    pc.overV     = settings.OverVSetpoint;
    pc.underV    = settings.UnderVSetpoint;
    pc.overT     = settings.OverTSetpoint;
    pc.underT    = settings.UnderTSetpoint;
    pc.socLoV    = settings.socLo;
    pc.socHiV    = settings.socHi;
    pc.numSeries = (settings.numSeries > 0) ? settings.numSeries : BMS_NUM_SERIES;
    bms.setConfig(pc);
}
