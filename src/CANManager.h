#pragma once
// =============================================================================
// CANManager.h  - multi-bus CAN transport + (for now) CSC protocol decode/TX.
//
// NOTE: this class currently also carries the i3/Mini-E slave-protocol decode and
// the vehicle-facing TX (SimpBMS summary + SdoServer). That slave-protocol code
// is slated to move behind lib/bms-core/slaves/CanSlaveProtocol - see REVIEW_NOTES.md.
//
// TX (SimpBMS protocol): frames 0x351/355/356/35A/35E/35F every 1 s
// RX (FreeRTOS task on Core 0):
//   - Charger/inverter heartbeat detection -> balance inhibit
//   BMW i3 variant (polled; confirmed vs the real SME):
//     - Command TX           0x080-0x087 (C7 10 00 ..) every 24 ms
//     - Cell frames          0x12N-0x15N (LE 16-bit mV); temps 0x17N; status 0x10N/1CN/1DN
//   Mini-E variant (polled):
//     - Cell voltage frames  0x0A0-0x15F (lower nibble=mod, upper nibble=type)
//     - Temperature frames   0x170-0x17F
//     - Command TX           0x080|nextmes (sent every loop iteration)
//
// Hardware: SN65HVD231 CAN transceiver on T-CAN485 board
//   PIN_CAN_TX / PIN_CAN_RX defined in pin_config.h
// =============================================================================
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bms_config.h"
#include "Fiat500eProtocol.h"   // FiatIsoTp (per-module ISO-TP reassembly state)
#include "can/ICanBackend.h"
#include "can/TwaiBackend.h"
#if MAX_CAN_BUSES > 1
#include "can/Mcp2515Backend.h"
#include "can/Mcp2518fdBackend.h"
#endif
#include "SdoServer.h"

// BMW i3 staging data - populated by CAN RX task, read by CanI3Source
#define I3_MAX_MODS     9   // index 0 unused; 1..8 = module address
struct I3SlaveData {
    float    cellV[12];     // cell voltages in volts (0.0 = not yet received)
    float    temp[2];       // temperatures in degC
    bool     fresh;         // true = new data since last read by CanI3Source
    uint32_t lastSeenMs;    // millis() timestamp of last received frame
    uint8_t  dmcBytes[8];   // raw DMC bytes from 0x4A0 reply (enumeration)
    uint16_t balMask;       // per-cell "balancing now" flags (bit c = cell c bleeding),
                            // from bit 7 of each cell-voltage frame's high byte
};

// VW CMU staging data - populated by CAN RX task, read by CanVwSource.
// Index 0 unused; 1..VW_MAX_MODS = module number.
struct VwSlaveData {
    float    cellV[VW_CELLS_PER_MOD];   // cell voltages in volts (0.0 = not received)
    float    temp[VW_TEMPS_PER_MOD];    // temperatures in degC (VW_TEMP_INVALID = absent)
    uint8_t  numCells;      // detected cell count (8/12/13) from highest sub-frame seen
    uint16_t balMask;       // per-cell bleed flags from MEB balance-status frame (display)
    bool     fresh;         // new data since last read by CanVwSource
    uint32_t lastSeenMs;    // millis() of last received cell frame
};

// Chrysler Pacifica BPCM staging data - populated by CAN RX task, read by
// CanPacificaSource. Index 0 unused; 1..PAC_MAX_MODS = module number.
struct PacSlaveData {
    float    cellV[PAC_CELLS_PER_MOD];  // cell voltages in volts
    float    temp[PAC_TEMPS_PER_MOD];   // temperatures in degC (PAC_TEMP_INVALID = absent)
    bool     fresh;
    uint32_t lastSeenMs;
};

// Fiat 500e CSC staging - populated by CAN RX task (ISO-TP reassembled), read by
// CanFiat500eSource. Index 0 unused; 1..FIAT_MAX_MODS = module number. Cells
// only for now (temperature/balance bytes not yet identified on the wire).
struct Fiat500eSlaveData {
    float    cellV[FIAT_MAX_CELLS_PER_MOD];  // cell voltages in volts
    uint8_t  numCells;                       // cells reported by this module
    bool     fresh;
    uint32_t lastSeenMs;
};

class CANManager {
public:
    CANManager();
    bool begin();
    void end();
    bool isRunning() const;

    // TX - SimpBMS summary frames
    void sendBatterySummary();

    // TX - BMW i3 CSC enumeration commands (called from SerialConsole / main).
    // bus defaults to 0 (the only CSC bus on a single-bus board); console
    // callers stay unchanged until a bus selector is added.
    void sendI3WakeFrame(int bus = 0);
    void sendI3FindUnassigned(int bus = 0);
    void sendI3AssignID(uint8_t newID, const uint8_t dmcBytes[8], int bus = 0);
    void sendI3ResetAllIDs(uint8_t maxID = 14, int bus = 0);
    void sendI3BalanceReset(int bus = 0);

    // Manual balance test (BMWI3): set a per-module bleed target in mV. The next
    // sendBMWI3Command() poll puts this target in bytes[0-1] for that module's
    // slot, so its CSC bleeds any cell above it. targetMv = 0 clears it (stop).
    // enByte = the command byte[4] to send for that slot while balancing - lets us
    // test which enable encoding the CSC wants without a rebuild (0x28 = our SME
    // 0x20 + SimpBMS balance bit 0x08; 0x08 = SimpBMS exact). Default 0x28.
    // Guarded/manual only - there is no auto-balancer yet.
    void setI3BalanceTarget(int bus, int addr, uint16_t targetMv, uint8_t enByte = 0x28);
    uint16_t getI3BalanceTarget(int bus, int addr) const;
    uint16_t getI3BalMask(int bus, int addr) const;   // per-cell bleeding flags

    // TX - Mini-E periodic command (CSC_VARIANT_MINIE, called from main loop per bus)
    void sendMiniECommand(int bus);

    // TX - BMWI3 periodic command (CSC_VARIANT_BMWI3, called from main loop per bus)
    // Sends confirmed SME format: C7 10 00 50 20 00 [counter] [CRC] on 0x080-0x087
    void sendBMWI3Command(int bus);

    // TX - VW CMU broadcast poll (CSC_VARIANT_VW_MEB): two standard 0x0BA frames 1 ms
    // apart, every VW_POLL_INTERVAL_MS. Call from the main-loop per-bus sequencer.
    void sendVWPoll(int bus);

    // Pacifica BPCM wake: pulse the external 12 V high-side switch on PIN_PAC_WAKE
    // so the BPCM starts broadcasting. No-op if PIN_PAC_WAKE < 0 (not wired).
    void pacificaWake();

    // TX - generic frame on a specific bus
    void sendFrame(int bus, uint32_t id, const uint8_t *data, uint8_t len, bool extended = false);

    // RX dispatch (called internally by RX task). `bus` = index of the bus the
    // frame arrived on, stamped onto the (bus, addr) module identity.
    void processRxFrame(int bus, const CanFrame &msg);

    // (Re)select the per-bus CSC decoder from settings.busVariant[bus]. Call
    // after any change to that setting (boot load/migrate, serial, web). The
    // RX task reads the resulting pointer live; see CANManager.cpp for why the
    // swap needs no lock.
    void bindBusVariant(int bus);

    // Charger/inverter heartbeat
    bool  getChargerActive() const;
    float getCanCurrentA()   const;
    bool  hasExternalDevice() const;   // true once a non-CSC frame received
    uint32_t getI3LastSeen(int bus, int addr) const;  // lastSeenMs for (bus, module addr)
    uint32_t getMsSinceLastRx() const;       // ms since most recent RX frame (0 = none yet / just arrived)

    // BMW i3 / Mini-E slave data (called by CanI3Source each BMS cycle)
    bool getI3SlaveData(int bus, int addr, I3SlaveData &out);

    // VW CMU slave data (called by CanVwSource each BMS cycle)
    bool getVwSlaveData(int bus, int addr, VwSlaveData &out);

    // Pacifica BPCM slave data (called by CanPacificaSource each BMS cycle)
    bool getPacSlaveData(int bus, int addr, PacSlaveData &out);

    // Fiat 500e CSC slave data (called by CanFiat500eSource each BMS cycle)
    bool getFiat500eSlaveData(int bus, int addr, Fiat500eSlaveData &out);

    // Unassigned CSC detection (set by RX task when 0x4A0 seen without known ID)
    bool  hasUnassignedCSC() const;
    void  clearUnassignedFlag();
    const uint8_t* getUnassignedDMC() const;

private:
    bool         running;

    // CAN transport: one backend per active bus, indexed by bus. Classic ESP32
    // has a single TWAI controller, so at most one bus uses twaiBackend; others
    // would be SPI backends (Phase 4b). backends[b] == nullptr if bus b is absent.
    // One RX task per bus; rxCtx carries each task's (this, bus).
    TwaiBackend  twaiBackend;
#if MAX_CAN_BUSES > 1
    Mcp2515Backend   mcpBackend[MAX_CAN_BUSES];     // CAN_MCP2515 buses
    Mcp2518fdBackend mcp2518Backend[MAX_CAN_BUSES]; // CAN_MCP2518FD buses
#endif
    ICanBackend *backends[MAX_CAN_BUSES];
    TaskHandle_t rxTaskHandles[MAX_CAN_BUSES];
    struct RxCtx { CANManager *self; int bus; };
    RxCtx        rxCtx[MAX_CAN_BUSES];

    uint32_t     lastChargerSeen;
    float        canCurrentA;
    bool         externalDeviceSeen;
    volatile uint32_t lastRxMs;   // millis() of last received frame; updated by RX task

    // Per-bus staging, indexed [bus][addr]. addr is 1..8 within each bus.
    I3SlaveData  i3data[MAX_CAN_BUSES][I3_MAX_MODS];

    // Accumulator for multi-sub-frame i3 cell sets
    struct I3CellAcc {
        float    cells[12];
        uint8_t  framesRx;   // bitmask: bits 0/1/2 = sub-frames 0/1/2 received
    } i3acc[MAX_CAN_BUSES][I3_MAX_MODS];

    // VW CMU staging + sub-frame accumulator, indexed [bus][module 1..VW_MAX_MODS].
    VwSlaveData  vwData[MAX_CAN_BUSES][VW_MAX_MODS + 1];
    struct VwCellAcc {
        uint16_t cellMv[VW_CELLS_PER_MOD];  // mV as decoded, before publish
        uint8_t  framesRx;   // bits 0..3 = sub-frames seen this presence window
        uint8_t  subSeen;    // sticky: highest sub-frame ever seen -> cell count
    } vwAcc[MAX_CAN_BUSES][VW_MAX_MODS + 1];
    uint32_t vwLastPoll[MAX_CAN_BUSES];   // millis() of last 0x0BA poll per bus

    // Pacifica BPCM staging + sub-frame accumulator, indexed [bus][module 1..PAC_MAX_MODS].
    PacSlaveData pacData[MAX_CAN_BUSES][PAC_MAX_MODS + 1];
    struct PacCellAcc {
        uint16_t cellMv[PAC_CELLS_PER_MOD];
        uint8_t  framesRx;   // bits 0..3 = the four cell sub-frames
    } pacAcc[MAX_CAN_BUSES][PAC_MAX_MODS + 1];

    // Fiat 500e CSC staging + per-module ISO-TP reassembly state, indexed
    // [bus][module 1..FIAT_MAX_MODS].
    Fiat500eSlaveData fiatData[MAX_CAN_BUSES][FIAT_MAX_MODS + 1];
    FiatIsoTp         fiatTp[MAX_CAN_BUSES][FIAT_MAX_MODS + 1];

    // Manual BMWI3 balance test: per-module bleed target in mV (0 = off) and the
    // command byte[4] enable encoding to use for that slot. The periodic command
    // poll writes these into the module's slot command.
    uint16_t i3BalTargetMv[MAX_CAN_BUSES][I3_MAX_MODS];
    uint8_t  i3BalEnByte  [MAX_CAN_BUSES][I3_MAX_MODS];

    // Mini-E command sequencer state (per bus)
    uint8_t  miniE_nextmes[MAX_CAN_BUSES];   // 0x00..0x0B, wraps at 0x0C
    uint8_t  miniE_mescycle[MAX_CAN_BUSES];  // 0x00..0x0F, wraps at 0x10
    uint8_t  miniE_testcycle[MAX_CAN_BUSES]; // 0..3, ramps up to enable measurements

    // Mini-E CRC8 helper
    uint8_t  miniEChecksum(uint32_t msgId, const uint8_t *buf, uint8_t len, uint8_t idx);

    // BMWI3 command counter (per bus, independent of miniE_mescycle)
    uint16_t bmwI3_counter[MAX_CAN_BUSES]; // cycle count: 0-3=init, 4+=steady state

    // Unassigned CSC enumeration state
    bool    unassignedSeen;
    uint8_t unassignedDMC[8];

    // CANopen SDO server (node 5) for the evj55 dashboard
    SdoServer sdoServer;

    // Per-variant CSC decode. Each returns true if it consumed the frame (so
    // the dispatcher stops); false lets the frame fall through to the CAN log
    // path (variants with non-cell traffic, e.g. VW/Pacifica/Fiat). The bound
    // decoder is the single source of truth for "what this bus speaks", so
    // these never re-check busVariant themselves.
    bool decodeBmwI3(int bus, const CanFrame &msg);
    bool decodeMiniE(int bus, const CanFrame &msg);
    bool decodeVW(int bus, const CanFrame &msg);
    bool decodePacifica(int bus, const CanFrame &msg);
    bool decodeFiat500e(int bus, const CanFrame &msg);

    // One decoder bound per bus by bindBusVariant(); nullptr = CSC none.
    typedef bool (CANManager::*CscDecoder)(int, const CanFrame &);
    CscDecoder busDecoder[MAX_CAN_BUSES];

    static void rxTaskFn(void *param);
};
