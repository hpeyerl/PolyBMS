// =============================================================================
// CANManager.cpp - multi-bus CAN transport + per-bus CSC protocol decode/TX.
//
// processRxFrame() dispatches on settings.busVariant[bus]: i3 / Mini-E decode is
// inline here; VW / Pacifica / Fiat decode via their *Protocol.h headers. Also
// owns the vehicle-facing TX (SimpBMS summary + CANopen SDO). Board- and
// variant-agnostic; see CANManager.h for the slave-protocol extraction note.
// =============================================================================
#include "CANManager.h"
#include "bms_config.h"
#include "pin_config.h"
#include "board_config.h"
#include "pool/PackManager.h"
#include "Logger.h"
#include "WiFiManager.h"
#include "CRC8.h"
#include "VWProtocol.h"
#include "PacificaProtocol.h"
#include "Fiat500eProtocol.h"

extern PackManager bms;
extern EEPROMSettings   settings;

CANManager::CANManager()
    : running(false),
      lastChargerSeen(0), canCurrentA(0.0f),
      externalDeviceSeen(false), lastRxMs(0),
      unassignedSeen(false)
{
    memset(i3data, 0, sizeof(i3data));
    memset(i3acc,  0, sizeof(i3acc));
    memset(vwData, 0, sizeof(vwData));
    memset(vwAcc,  0, sizeof(vwAcc));
    memset(pacData, 0, sizeof(pacData));
    memset(pacAcc,  0, sizeof(pacAcc));
    memset(fiatData, 0, sizeof(fiatData));
    memset(fiatTp,   0, sizeof(fiatTp));
    memset(vwLastPoll, 0, sizeof(vwLastPoll));
    // Temps start at the "absent" sentinel (NOT 0, which reads as a real 0 C and
    // would skew the pack average before any temp frame arrives). The sources
    // publish only sensors above the pack's -70 C ignore threshold.
    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        for (int m = 0; m <= VW_MAX_MODS; m++)
            for (int t = 0; t < VW_TEMPS_PER_MOD; t++)
                vwData[b][m].temp[t] = VW_TEMP_INVALID;
        for (int m = 0; m <= PAC_MAX_MODS; m++)
            for (int t = 0; t < PAC_TEMPS_PER_MOD; t++)
                pacData[b][m].temp[t] = PAC_TEMP_INVALID;
    }
    memset(i3BalTargetMv, 0, sizeof(i3BalTargetMv));
    memset(i3BalEnByte,   0, sizeof(i3BalEnByte));
    memset(unassignedDMC, 0, sizeof(unassignedDMC));
    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        backends[b]        = nullptr;
        rxTaskHandles[b]   = nullptr;
        rxCtx[b].self      = this;
        rxCtx[b].bus       = b;
        miniE_nextmes[b]   = 0;
        miniE_mescycle[b]  = 0;
        miniE_testcycle[b] = 0;
        bmwI3_counter[b] = 0;
        busDecoder[b]    = nullptr;   // bound from settings in begin()
    }
}

bool CANManager::begin()
{
    // Bring up one backend per entry in the compile-time board table. Classic
    // ESP32 has a single native TWAI controller, so only the first CAN_TWAI bus
    // uses it; a second TWAI entry is rejected. MCP2515 (SPI) arrives in 4b.
    bool anyUp    = false;
    bool twaiUsed = false;
    for (int b = 0; b < kNumBuses; b++) {
        const CanBusDef &def = kBuses[b];
        if (def.transport == CAN_TWAI) {
            if (twaiUsed) {
                Logger::error("CAN%d: second TWAI bus unsupported (one controller)", b);
                continue;
            }
            backends[b] = &twaiBackend;
            twaiUsed    = true;
        } else if (def.transport == CAN_MCP2515) {
#if MAX_CAN_BUSES > 1
            backends[b] = &mcpBackend[b];
#else
            Logger::error("CAN%d: MCP2515 requires MAX_CAN_BUSES>1", b);
            continue;
#endif
        } else if (def.transport == CAN_MCP2518FD) {
#if MAX_CAN_BUSES > 1
            backends[b] = &mcp2518Backend[b];
#else
            Logger::error("CAN%d: MCP2518FD requires MAX_CAN_BUSES>1", b);
            continue;
#endif
        } else {
            Logger::error("CAN%d: unknown transport %d", b, (int)def.transport);
            continue;
        }
        CanBackendConfig cfg = {};
        cfg.txPin   = def.txPin;
        cfg.rxPin   = def.rxPin;
        cfg.baud    = def.baud;
        cfg.csPin   = def.csPin;
        cfg.intPin  = def.intPin;
        cfg.sckPin  = def.sckPin;
        cfg.misoPin = def.misoPin;
        cfg.mosiPin = def.mosiPin;
        cfg.oscFreq = def.oscFreq;
        if (!backends[b]->begin(cfg)) {   // backend logs the specific failure
            backends[b] = nullptr;
            continue;
        }
        if (def.transport == CAN_TWAI)
            Logger::info("CAN%d started (TWAI): TX=GPIO%d RX=GPIO%d %ukbps",
                         b, def.txPin, def.rxPin, (unsigned)(def.baud / 1000));
        else
            Logger::info("CAN%d started (%s): CS=GPIO%d INT=GPIO%d %ukbps",
                         b, def.transport == CAN_MCP2518FD ? "MCP2518FD" : "MCP2515",
                         def.csPin, def.intPin, (unsigned)(def.baud / 1000));
        anyUp = true;
    }
    if (!anyUp)
        return false;

    running  = true;
    lastRxMs = 0;   // disarm the liveness watchdog until the first frame arrives
    // Bind each bus's decoder from the (already loaded/migrated) settings before
    // any RX task can run.
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        bindBusVariant(b);
    for (int b = 0; b < kNumBuses; b++) {
        if (!backends[b])
            continue;
        char name[12];
        snprintf(name, sizeof(name), "CAN_RX%d", b);
        xTaskCreatePinnedToCore(rxTaskFn, name, 4096, &rxCtx[b], 5, &rxTaskHandles[b], 0);
    }
    // Send the wake frame only on Mini-E buses (the i3 bus variant polls instead;
    // NONE has no CSCs).
    for (int b = 0; b < kNumBuses; b++) {
        if (!backends[b])
            continue;
        if (settings.busVariant[b] == CSC_VARIANT_MINIE)
            sendI3WakeFrame(b);
    }
    return true;
}

void CANManager::end()
{
    if (!running)
        return;
    running = false;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (rxTaskHandles[b]) { vTaskDelete(rxTaskHandles[b]); rxTaskHandles[b] = nullptr; }
    // Each bus references a distinct backend (one TWAI max, rest SPI), so ending
    // per non-null pointer never double-ends the same controller.
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (backends[b]) { backends[b]->end(); backends[b] = nullptr; }
    Logger::info("CAN stopped");
}

bool CANManager::isRunning() const { return running; }

uint32_t CANManager::getMsSinceLastRx() const {
    // Compute the elapsed time HERE so no caller can underflow it. The RX task
    // (other core) may stamp lastRxMs a tick ahead of our millis(); return 0
    // (= alive) for that future stamp instead of a bogus ~49-day result. 0 also
    // means "never seen yet", which leaves the liveness watchdog disarmed.
    uint32_t t = lastRxMs;              // atomic volatile read (32-bit aligned)
    if (t == 0)
        return 0;
    uint32_t n = millis();
    return (n >= t) ? (n - t) : 0;
}

void CANManager::rxTaskFn(void *param)
{
    RxCtx       *ctx     = (RxCtx *)param;
    CANManager  *self    = ctx->self;
    int          bus     = ctx->bus;
    ICanBackend *backend = self->backends[bus];
    CanFrame     frame;
    while (self->running) {
        if (backend->receive(frame, 100)) {
            self->lastRxMs = millis();   // liveness heartbeat for main-loop watchdog
            self->processRxFrame(bus, frame);
        } else {
            // Receive timeout: let the backend handle transport-level recovery
            // (e.g. TWAI bus-off). On a recovery we reset the per-bus application
            // state that the fresh controller invalidates.
            switch (backend->poll()) {
                case CanPollResult::Recovered:
                    self->bmwI3_counter[bus] = 0;
                    for (int m = 0; m < I3_MAX_MODS; m++)
                        self->i3data[bus][m].lastSeenMs = 0;
                    self->lastRxMs = 0;   // grace period: re-arm only after RX resumes
                    break;
                case CanPollResult::Dead:
                    self->running = false;
                    break;
                case CanPollResult::Idle:
                    break;
            }
        }
    }
    vTaskDelete(nullptr);
}

void CANManager::processRxFrame(int bus, const CanFrame &msg)
{
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    // Charger heartbeat - only counts on the vehicle bus
    if (bus == settings.vehicleBus &&
        (id == settings.chargerHeartbeatID || id == 0x305 || id == 0x306)) {
        lastChargerSeen    = millis();
        externalDeviceSeen = true;
        if ((id == 0x305 || id == 0x306) && dlc >= 2) {
            int16_t raw = (int16_t)((msg.data[0] << 8) | msg.data[1]);
            canCurrentA = raw * 0.1f;
        }
    }

    // SDO server request (CANopen) - vehicle bus only. Responds on 0x585.
    if (bus == settings.vehicleBus && id == SDO_SERVER_RX_COB) {
        externalDeviceSeen = true;
        sdoServer.handleRequest(msg.data, dlc);
        return;
    }

    // Per-bus CSC decode. The decoder bound for this bus (if any) gets first
    // crack; it returns true when it owns the frame. Everything else - and any
    // in-variant frame the decoder lets through (VW/Pacifica/Fiat non-cell
    // traffic) - falls to the external-device / log path below.
    CscDecoder dec = busDecoder[bus];
    if (dec && (this->*dec)(bus, msg))
        return;

    // Any frame outside the CSC range means an external device (inverter/charger)
    // is present that will ACK our Victron summary frames.
    if (bus == settings.vehicleBus && (id < 0x080 || id > 0x1FF))
        externalDeviceSeen = true;
    wifiLogCAN((uint8_t)bus, id, (uint8_t *)msg.data, dlc);
}

// Bind this bus's decoder from its CSC variant. The single pointer store is
// atomic on the ESP32 (aligned 32-bit), so the RX task on core 0 reads a
// complete old-or-new value without a lock - the same guarantee the live
// settings.busVariant[] byte read had before this became a bound pointer.
void CANManager::bindBusVariant(int bus)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return;
    switch (settings.busVariant[bus]) {
        case CSC_VARIANT_BMWI3:    busDecoder[bus] = &CANManager::decodeBmwI3;    break;
        case CSC_VARIANT_MINIE:    busDecoder[bus] = &CANManager::decodeMiniE;    break;
        case CSC_VARIANT_VW_MEB:   busDecoder[bus] = &CANManager::decodeVW;       break;
        case CSC_VARIANT_PACIFICA: busDecoder[bus] = &CANManager::decodePacifica; break;
        case CSC_VARIANT_FIAT500E: busDecoder[bus] = &CANManager::decodeFiat500e; break;
        default:                   busDecoder[bus] = nullptr;                     break; // none/unset
    }
}

// ==========================================================================
// BMW i3 CSC (BMWI3 variant) - confirmed protocol from SME capture
//
// Frame ID structure: upper byte = type, lower nibble = module address (0-based)
//   0x10N = CSC heartbeat/status (N = module addr)
//   0x11N = CSC init/ack
//   0x12N = cells 1-3   (LE 16-bit, 1mV/bit, D7=0, D8=CRC)
//   0x13N = cells 4-6
//   0x14N = cells 7-9
//   0x15N = cells 10-12
//   0x16N = raw NTC ADC values (3x LE 16-bit thermistors, D7=0, D8=CRC)
//   0x17N = status2: D1-D4 = NTC cell temps (val-40 degC); D5 = CSC IC temp
//   0x1CN = balance/fault status flags
//   0x1DN = additional status flags
// 0x4A0 is the (unverified) enumeration DMC reply; the real 0x080/0x0A0
// management commands are seen from the SME.
//
// (A former native 0x3D1-0x3D8 / 0x3B1-0x3B8 cell+temp decode was removed -
//  fabricated upstream scheme, matched no real i3 CSC.)
// ==========================================================================
bool CANManager::decodeBmwI3(int bus, const CanFrame &msg)
{
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    // Enumeration reply 0x4A0 (unverified on hardware; kept for the enumerate flow)
    if (id == 0x4A0 && dlc >= 8) {
        memcpy(unassignedDMC, msg.data, 8);
        unassignedSeen = true;
        Logger::info("CAN: unassigned CSC DMC: %02X %02X %02X %02X %02X %02X %02X %02X",
                     msg.data[0], msg.data[1], msg.data[2], msg.data[3],
                     msg.data[4], msg.data[5], msg.data[6], msg.data[7]);
        return true;
    }

    if (id < BMWI3_CELL_BASE || id > 0x1FF)
        return false;

    int mod_addr = (int)(id & 0x00F);         // lower nibble = module address
    int type     = (int)(id & 0x1F0) >> 4;   // bits[7:4] = frame type
    int mod      = mod_addr + 1;              // 1-based slot
    if (mod < 1 || mod >= I3_MAX_MODS)
        return true;

    // Cell voltage frames: type 0x12-0x15, 3 cells each, LE 16-bit, 1mV/bit
    if (type >= 0x12 && type <= 0x15 && dlc >= 6) {
        int sub  = type - 0x12;  // 0=cells1-3, 1=cells4-6, 2=cells7-9, 3=cells10-12
        int base = sub * 3;
        for (int cell = 0; cell < 3; cell++) {
            uint8_t  lo = msg.data[cell * 2];
            uint8_t  hi = msg.data[cell * 2 + 1];
            // The CSC reports a 14-bit voltage; the top 2 bits of the high byte
            // are flags (bit 7 is set while balancing), so mask with 0x3F for the
            // voltage. (Previously this used the raw 16-bit value and the <5000
            // test silently DROPPED any balancing cell - fixed here. The balance
            // state comes from the 0x10N status frame, not bit 7, which is not a
            // reliable per-cell indicator on these real-SME modules.)
            uint16_t mv = (uint16_t)lo | ((uint16_t)(hi & 0x3F) << 8);
            if (mv > 0 && mv < 5000)
                i3acc[bus][mod].cells[base + cell] = mv * 0.001f;
        }
        i3acc[bus][mod].framesRx |= (1 << sub);
        if (i3acc[bus][mod].framesRx == 0x0F) {
            memcpy(i3data[bus][mod].cellV, i3acc[bus][mod].cells, sizeof(i3acc[bus][mod].cells));
            i3data[bus][mod].fresh      = true;
            i3data[bus][mod].lastSeenMs = millis();
            i3acc[bus][mod].framesRx    = 0;
        }
        return true;
    }

    // Status2 frame, type 0x17: D1-D4 (data[0..3]) are the module's NTC cell
    // thermistors, each (value - 40) degC — all read ~ambient when cold-
    // soaked. D5 (data[4]) is the CSC's own IC/board temperature (self-heats,
    // varies per module); reading it as the cell temp was the long-standing
    // "wrong bitfield" bug. Report coolest/warmest of the real NTCs.
    if (type == 0x17 && dlc >= 4) {
        int tmin = 127, tmax = -128;
        for (int sensor = 0; sensor < 4; sensor++) {
            int tempC = (int)msg.data[sensor] - 40;
            if (tempC < tmin)
                tmin = tempC;
            if (tempC > tmax)
                tmax = tempC;
        }
        i3data[bus][mod].temp[0]    = (float)tmin;   // coolest NTC
        i3data[bus][mod].temp[1]    = (float)tmax;   // warmest NTC
        i3data[bus][mod].lastSeenMs = millis();
        return true;
    }

    // Raw NTC ADC frame: type 0x16 — store for diagnostics
    if (type == 0x16 && dlc >= 6) {
        memcpy(i3data[bus][mod].dmcBytes, msg.data, 6);
        return true;
    }

    // Heartbeat / status: type 0x10. Per SimpBMS/mbuhansen the module's per-cell
    // balance bitmask lives here: data[4] = low 8 cells, low nibble of data[5] =
    // upper 4 cells (12 bits). CONFIRMED on the bench: reads 0xFFF while a module
    // actively bleeds (target below every cell), 0x000 when idle. This is the
    // authoritative balance indicator (bit 7 of the cell frames is NOT reliable
    // on these real-SME modules).
    if (type == 0x10) {
        i3data[bus][mod].lastSeenMs = millis();
        if (dlc >= 6) {
            i3data[bus][mod].balMask =
                (uint16_t)msg.data[4] | ((uint16_t)(msg.data[5] & 0x0F) << 8);
        }
        return true;
    }

    return true;   // other in-range i3 frame (0x11/0x1C/0x1D): consumed, not logged
}

// Mini-E CSC: cells 0x0A0-0x15F, temps 0x170-0x17F.
// Lower nibble = module (1-based), upper nibble = sub-frame type
//   0x0N0 = error/balance status
//   0x0N2 = cells 0-2   0x0N3 = cells 3-5   0x0N4 = cells 6-8   0x0N5 = cells 9-11
bool CANManager::decodeMiniE(int bus, const CanFrame &msg)
{
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    if (id >= MINIE_CELL_BASE && id <= MINIE_CELL_MAX) {
        int mod_addr = (int)(id & 0x00F);          // module number 1..8
        int type     = (int)((id & 0x0F0)>>4);     // sub-frame type
        int mod      = mod_addr + 1;
        int sub = -1;

        if (mod < 1 || mod >= I3_MAX_MODS)
            return true;

        if (type < 6 && type > 1)
            sub = type-2;    // 0x20>>4-2 = 0

        if (sub >= 0 && dlc >= 6) {
            int base = sub * 3;
            for (int cell = 0; cell < 3; cell++) {
                uint8_t lo = msg.data[cell * 2];
                uint8_t hi = msg.data[cell * 2 + 1];
                if (hi < 0x40)
                    i3acc[bus][mod].cells[base + cell] = float(lo + (hi & 0x3F) * 256) / 1000.0f;
            }
            i3acc[bus][mod].framesRx |= (1 << sub);
            if (i3acc[bus][mod].framesRx == 0x0F) {
                memcpy(i3data[bus][mod].cellV, i3acc[bus][mod].cells, sizeof(i3acc[bus][mod].cells));
                i3data[bus][mod].fresh      = true;
                i3data[bus][mod].lastSeenMs = millis();
                i3acc[bus][mod].framesRx    = 0;
            }
        }
        return true;
    }

    if (id >= MINIE_TEMP_BASE && id <= MINIE_TEMP_MAX) {
        int mod = (int)(id & 0x00F) + 1;
        if (mod < 1 || mod >= I3_MAX_MODS || dlc < 2)
            return true;
        i3data[bus][mod].temp[0]    = (float)msg.data[0] - 40.0f;
        i3data[bus][mod].temp[1]    = (float)msg.data[1] - 40.0f;
        i3data[bus][mod].lastSeenMs = millis();
        return true;
    }

    return false;
}

// ==========================================================================
// VW CMU (MEB / MQB) - CSC_VARIANT_VW_MEB. Decoders in VWProtocol.h (pure, ported
// from Tom de Bree's VWBMSV2). Cells STANDARD 0x1B0-0x1EE; temps/balstat are
// EXTENDED. Active balancing is NOT wired (see bms_config.h) - read-only here.
// Non-cell / unknown VW frames return false -> CAN log path.
// ==========================================================================
bool CANManager::decodeVW(int bus, const CanFrame &msg)
{
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    int module, sub;
    if (!msg.extended && vwCellIdToModule(id, module, sub)) {
        if (module < 1 || module > VW_MAX_MODS)
            return true;
        if (!vwCellFrameValid(sub, msg.data, dlc))
            return true;
        uint16_t mv[4];
        int n = vwDecodeCells(sub, msg.data, mv);
        VwCellAcc &acc = vwAcc[bus][module];
        if (sub == 3)
            acc.cellMv[12] = mv[0];
        else
            for (int cell = 0; cell < n; cell++)
                acc.cellMv[sub * 4 + cell] = mv[cell];
        acc.framesRx |= (1 << sub);
        acc.subSeen  |= (1 << sub);
        // Presence: cells 1-8 (sub 0 and 1) both arrived -> publish the module.
        if (vwPresenceComplete(acc.framesRx)) {
            int nc = vwCellsFromSubFrames(acc.subSeen);
            VwSlaveData &slave = vwData[bus][module];
            slave.numCells = (uint8_t)nc;
            for (int cell = 0; cell < nc && cell < VW_CELLS_PER_MOD; cell++)
                slave.cellV[cell] = acc.cellMv[cell] * 0.001f;
            slave.fresh      = true;
            slave.lastSeenMs = millis();
            acc.framesRx = 0;   // begin a fresh presence window
        }
        return true;
    }
    if (msg.extended && id >= VW_TEMP1_ID_MIN && id <= VW_TEMP1_ID_MAX) {
        int mod = vwTemp1Module(id);
        if (mod < 1 || mod > VW_MAX_MODS)
            return true;
        VwTempResult result;
        if (vwDecodeTemp1(msg.data, dlc, result)) {
            VwSlaveData &slave = vwData[bus][mod];
            for (int sensor = 0; sensor < VW_TEMPS_PER_MOD; sensor++)
                if (result.state[sensor] != VW_T_UNCHANGED)
                    slave.temp[sensor] = result.t[sensor];
            if (result.hasBalstat)
                slave.balMask = (uint16_t)result.balstat;
            slave.lastSeenMs = millis();
        }
        return true;
    }
    if (msg.extended && id >= VW_TEMP2_ID_MIN && id <= VW_TEMP2_ID_MAX) {
        int mod = vwTemp2Module(id);
        if (mod < 1 || mod > VW_MAX_MODS)
            return true;
        VwTempResult result;
        if (vwDecodeTemp2(msg.data, dlc, result)) {
            vwData[bus][mod].temp[0]    = result.t[0];
            vwData[bus][mod].lastSeenMs = millis();
        }
        return true;
    }
    if (msg.extended && id >= VW_BALSTAT_ID_MIN && id <= VW_BALSTAT_ID_MAX) {
        int mod = vwBalstatModule(id);
        if (mod < 1 || mod > VW_MAX_MODS)
            return true;
        uint32_t bs;
        if (vwDecodeBalstat(msg.data, dlc, bs))
            vwData[bus][mod].balMask = (uint16_t)bs;
        return true;
    }
    return false;   // not a VW slave frame -> fall through to log
}

// ==========================================================================
// Chrysler Pacifica PHEV BPCM - CSC_VARIANT_PACIFICA (RX-only, all STANDARD
// IDs). Decoders in PacificaProtocol.h. Coolant (0x307) and status (0x150)
// have no pool fields; they return false -> CAN log (GVRET-snoopable).
// ==========================================================================
bool CANManager::decodePacifica(int bus, const CanFrame &msg)
{
    if (msg.extended)
        return false;
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    int module, sub;
    if (pacCellIdToModule(id, module, sub)) {
        if (module < 1 || module > PAC_MAX_MODS)
            return true;
        uint16_t mv[4];
        if (pacDecodeCells(msg.data, dlc, mv) == 4) {
            PacCellAcc &acc = pacAcc[bus][module];
            for (int cell = 0; cell < 4; cell++)
                acc.cellMv[sub * 4 + cell] = mv[cell];
            acc.framesRx |= (1 << sub);
            if (acc.framesRx == 0x0F) {   // all four sub-frames = 16 cells
                PacSlaveData &slave = pacData[bus][module];
                for (int cell = 0; cell < PAC_CELLS_PER_MOD; cell++)
                    slave.cellV[cell] = acc.cellMv[cell] * 0.001f;
                slave.fresh      = true;
                slave.lastSeenMs = millis();
                acc.framesRx = 0;
            }
        }
        return true;
    }
    int firstMod = pacTempIdFirstModule(id);
    if (firstMod) {
        float temps[6];
        if (pacDecodeTemps(msg.data, dlc, temps)) {
            for (int offset = 0; offset < 3; offset++) {
                int mod = firstMod + offset;
                if (mod < 1 || mod > PAC_MAX_MODS)
                    continue;
                pacData[bus][mod].temp[0]    = temps[2 * offset];
                pacData[bus][mod].temp[1]    = temps[2 * offset + 1];
                pacData[bus][mod].lastSeenMs = millis();
            }
        }
        return true;
    }
    return false;   // 0x307 / 0x150 / anything else -> fall through to log
}

// ==========================================================================
// Fiat 500e (1st gen) internal CSC bus - CSC_VARIANT_FIAT500E. UDS/ISO-TP;
// reassembler + cell decode in Fiat500eProtocol.h. Cells only for now; temps
// and balance are not yet identified on the wire (scaffold for Peterson).
// ==========================================================================
bool CANManager::decodeFiat500e(int bus, const CanFrame &msg)
{
    if (msg.extended)
        return false;
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;

    int mod0 = fiatCscIdToModule(id);
    if (mod0 >= 0) {
        int addr = mod0 + 1;                       // 1-based module for staging/pool
        FiatIsoTp &tp = fiatTp[bus][addr];
        if (fiatIsoTpFeed(tp, msg.data, dlc)) {    // true once a message is complete
            uint16_t mv[FIAT_MAX_CELLS_PER_MOD];
            int n = fiatDecodeCells(tp.buf, tp.len, mod0, mv, FIAT_MAX_CELLS_PER_MOD);
            if (n > 0) {
                Fiat500eSlaveData &slave = fiatData[bus][addr];
                slave.numCells = (uint8_t)n;
                for (int cell = 0; cell < n; cell++)
                    slave.cellV[cell] = mv[cell] * 0.001f;
                slave.fresh      = true;
                slave.lastSeenMs = millis();
            }
        }
        return true;
    }
    return false;   // request / other (even) IDs -> fall through to log
}

bool  CANManager::getChargerActive() const {
    if (lastChargerSeen == 0)
        return false;
    return (millis() - lastChargerSeen) < CHARGER_TIMEOUT_MS;
}
float CANManager::getCanCurrentA()    const { return canCurrentA; }
bool  CANManager::hasExternalDevice() const { return externalDeviceSeen; }

uint32_t CANManager::getI3LastSeen(int bus, int addr) const {
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return 0;
    if (addr < 1 || addr >= I3_MAX_MODS)
        return 0;
    return i3data[bus][addr].lastSeenMs;
}

bool CANManager::getI3SlaveData(int bus, int addr, I3SlaveData &out)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return false;
    if (addr < 1 || addr >= I3_MAX_MODS)
        return false;
    out = i3data[bus][addr];
    i3data[bus][addr].fresh = false;
    return out.lastSeenMs > 0;
}

bool CANManager::getVwSlaveData(int bus, int addr, VwSlaveData &out)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return false;
    if (addr < 1 || addr > VW_MAX_MODS)
        return false;
    out = vwData[bus][addr];
    vwData[bus][addr].fresh = false;
    return out.lastSeenMs > 0;
}

bool CANManager::getPacSlaveData(int bus, int addr, PacSlaveData &out)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return false;
    if (addr < 1 || addr > PAC_MAX_MODS)
        return false;
    out = pacData[bus][addr];
    pacData[bus][addr].fresh = false;
    return out.lastSeenMs > 0;
}

bool CANManager::getFiat500eSlaveData(int bus, int addr, Fiat500eSlaveData &out)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES)
        return false;
    if (addr < 1 || addr > FIAT_MAX_MODS)
        return false;
    out = fiatData[bus][addr];
    fiatData[bus][addr].fresh = false;
    return out.lastSeenMs > 0;
}

bool           CANManager::hasUnassignedCSC()    const { return unassignedSeen; }
void           CANManager::clearUnassignedFlag()       { unassignedSeen = false; }
const uint8_t* CANManager::getUnassignedDMC()    const { return unassignedDMC; }

void CANManager::sendI3WakeFrame(int bus)
{
    uint8_t data[8] = {0};
    sendFrame(bus, BMW_I3_WAKE_ID, data, 8);
    Logger::info("CAN%d: i3 wake frame sent (0x%03X)", bus, BMW_I3_WAKE_ID);
}

void CANManager::sendI3FindUnassigned(int bus)
{
    uint8_t data[8] = {0x37, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    Logger::debug("CAN%d: i3 find-unassigned sent", bus);
}

void CANManager::sendI3AssignID(uint8_t newID, const uint8_t dmcBytes[8], int bus)
{
    uint8_t data[8];
    data[0] = 0x12; data[1] = 0xAB;
    memcpy(&data[2], dmcBytes, 4);
    data[6] = 0xFF; data[7] = 0xFF;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(30);

    data[1] = 0xBA;
    memcpy(&data[2], dmcBytes + 4, 4);
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(10);

    memset(data, 0xFF, 8);
    data[0] = 0x5B; data[1] = newID;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(10);

    memset(data, 0xFF, 8);
    data[0] = 0x37; data[1] = newID;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    Logger::info("CAN%d: i3 assigned ID %d", bus, newID);
}

void CANManager::sendI3ResetAllIDs(uint8_t maxID, int bus)
{
    uint8_t data[8] = {0xA1, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    for (uint8_t id = 0; id <= maxID; id++) {
        data[1] = id;
        sendFrame(bus, BMW_I3_CMD_ID, data, 8);
        delay(2);
    }
    Logger::info("CAN%d: i3 ID reset broadcast (0..%d)", bus, maxID);
}

void CANManager::sendI3BalanceReset(int bus)
{
    uint8_t data[8] = {0xFF, 0x00, 0xCD, 0xA2, 0x00, 0x00, 0x00, 0x00};
    sendFrame(bus, BMW_I3_BAL_RESET_ID, data, 8);
    Logger::info("CAN%d: i3 balance reset sent", bus);
}

// =============================================================================
// Mini-E support (CSC_VARIANT_MINIE)
//
// The Mini-E CSC CAN protocol decode (frame layout, command sequencing, CRC)
// originates in SimpBMS / BMWI3BMS (Tom de Bree, Simp ECO Engineering, MIT,
// (c) 2019; https://github.com/Tom-evnut/BMWI3BMS), alongside the BMW i3 CSC
// support it shares code with.
// =============================================================================

// CRC8 per-id finalxor table from SimpBMS / BMWI3BMS (Tom de Bree, Simp ECO
// Engineering, MIT, (c) 2019; https://github.com/Tom-evnut/BMWI3BMS). Shared by
// the Mini-E and BMW i3 command CRC. (Was mis-credited to BMWPhevBMS, which is a
// different - serial/bq76 - protocol.)
static const uint8_t miniE_finalxor[12] = {
    0xCF, 0xF5, 0xBB, 0x81, 0x27, 0x1D, 0x53, 0x69, 0x02, 0x38, 0x76, 0x4C
};

uint8_t CANManager::miniEChecksum(uint32_t msgId, const uint8_t *buf, uint8_t len, uint8_t idx)
{
    static CRC8 crc8;
    static bool crc8_init = false;
    if (!crc8_init) { crc8.begin(); crc8_init = true; }
    uint8_t canmes[11];
    canmes[0] = (msgId >> 8) & 0xFF;
    canmes[1] =  msgId       & 0xFF;
    int meslen = len + 1;
    for (int i = 0; i < len - 1; i++)
        canmes[i + 2] = buf[i];
    return crc8.get_crc8(canmes, meslen, miniE_finalxor[idx % 12]);
}

void CANManager::sendMiniECommand(int bus)
{
    if (!running)
        return;

    if (miniE_mescycle[bus] > 0x0F)
        miniE_mescycle[bus] = 0;

    if (miniE_nextmes[bus] >= 0x0C) {
        miniE_nextmes[bus] = 0;
        if (miniE_testcycle[bus] < 4)
            miniE_testcycle[bus]++;
    }

    uint32_t msgId = MINIE_CMD_BASE | miniE_nextmes[bus];
    uint8_t buf[8] = {0};

    buf[0] = 0x68; buf[1] = 0x10;
    buf[2] = 0x00;

    if (miniE_testcycle[bus] < 3) {
        buf[3] = 0x00; buf[4] = 0x00;
    } else {
        buf[3] = 0x50;
        buf[4] = 0x00;
    }
    buf[5] = 0x00;
    buf[6] = miniE_mescycle[bus] << 4;
    if (miniE_testcycle[bus] == 2)
        buf[6] |= 0x04;
    buf[7] = miniEChecksum(msgId, buf, 8, miniE_nextmes[bus]);

    sendFrame(bus, msgId, buf, 8);

    miniE_mescycle[bus]++;
    miniE_nextmes[bus]++;
}

// =============================================================================
// BMWI3 TX command (CSC_VARIANT_BMWI3)
//
// Confirmed SME TX format from CAN capture:
//   IDs:  0x080-0x087 (one per CSC slot, addresses 0-7)
//   Data: C7 10 00 [D4] 20 00 [counter] [CRC]
//   CRC:  CRC8 poly=0x1D init=0xFF, input=[0x00, id_lo, D1-D7],
//         XOR result with miniE_finalxor[slot]
//
// Init sequence (D4 progression, first 4 cycles):
//   Cycle 0: D4=0x00, counter=0x10
//   Cycle 1: D4=0x00, counter=0x20
//   Cycle 2: D4=0x00, counter=0x34
//   Cycle 3: D4=0x10, counter=0x40
//   Cycle 4+: D4=0x50, counter increments 0x10 per cycle (steady state)
// =============================================================================
void CANManager::sendBMWI3Command(int bus)
{
    if (!running)
        return;

    uint8_t d4;
    uint8_t counter;

    // Init sequence: 4 special cycles before steady state
    static const uint8_t init_d4[4]      = { 0x00, 0x00, 0x00, 0x10 };
    static const uint8_t init_counter[4] = { 0x10, 0x20, 0x34, 0x40 };

    uint16_t ctr = bmwI3_counter[bus];
    if (ctr < 4) {
        // Still in init sequence
        d4      = init_d4[ctr];
        counter = init_counter[ctr];
    } else {
        // Steady state: D4=0x50, counter runs 0x50, 0x60, ... wrapping
        d4      = 0x50;
        counter = 0x40 + ((ctr - 3) * 0x10) & 0xFF;
    }

    for (uint8_t slot = 0; slot < 8; slot++) {
        uint32_t msgId = MINIE_CMD_BASE | slot;
        uint8_t buf[8];
        // Bytes[0-1] are the bleed target (little-endian mV): the CSC balances any
        // cell above it. Normal idle target 0x10C7 (4295mV) is above every cell,
        // so nothing bleeds. A manual balance test lowers it for one module so its
        // CSC drains the cells above the chosen level. (Target-in-command scheme
        // per SimpBMS/BMWI3BMS, Tom de Bree; our byte[4]=0x20 is the real-SME
        // capture value rather than SimpBMS's 0x08 - validated against the module's
        // own balance-flag reply.)
        uint16_t tgt = i3BalTargetMv[bus][slot + 1];   // slot s <-> module index s+1
        uint16_t t   = (tgt != 0) ? tgt : 0x10C7;
        buf[0] = t & 0xFF;
        buf[1] = (t >> 8) & 0xFF;
        buf[2] = 0x00;
        buf[3] = d4;
        // byte[4]: normal SME capture value 0x20; while this slot is bleed-targeted,
        // use its configured enable encoding (default 0x28 = 0x20 | SimpBMS 0x08).
        buf[4] = (tgt != 0) ? i3BalEnByte[bus][slot + 1] : 0x20;
        buf[5] = 0x00;
        buf[6] = counter;
        buf[7] = miniEChecksum(msgId, buf, 8, slot);
        sendFrame(bus, msgId, buf, 8);
    }

    bmwI3_counter[bus]++;
}

// Manual BMWI3 balance test accessors. addr is the 1-based module index (CSC id+1).
void CANManager::setI3BalanceTarget(int bus, int addr, uint16_t targetMv, uint8_t enByte)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES || addr < 1 || addr >= I3_MAX_MODS)
        return;
    i3BalTargetMv[bus][addr] = targetMv;
    i3BalEnByte[bus][addr]   = enByte;
    if (targetMv)
        Logger::info("CAN%d mod %d balance target %umV (en=0x%02X)", bus, addr, targetMv, enByte);
    else
        Logger::info("CAN%d mod %d balance target cleared", bus, addr);
}

uint16_t CANManager::getI3BalanceTarget(int bus, int addr) const
{
    if (bus < 0 || bus >= MAX_CAN_BUSES || addr < 1 || addr >= I3_MAX_MODS)
        return 0;
    return i3BalTargetMv[bus][addr];
}

uint16_t CANManager::getI3BalMask(int bus, int addr) const
{
    if (bus < 0 || bus >= MAX_CAN_BUSES || addr < 1 || addr >= I3_MAX_MODS)
        return 0;
    return i3data[bus][addr].balMask;
}

// =============================================================================
// VW CMU poll (CSC_VARIANT_VW_MEB): two broadcast frames on 0x0BA 1 ms apart. The
// main-loop sequencer throttles the call to VW_POLL_INTERVAL_MS. Standard-ID.
// (VWProtocol.h VW_POLL_FRAME_1/2, ported from Tom de Bree's VWBMSV2.)
// =============================================================================
void CANManager::sendVWPoll(int bus)
{
    if (!running)
        return;
    sendFrame(bus, VW_POLL_ID, VW_POLL_FRAME_1, 8);
    delay(1);
    sendFrame(bus, VW_POLL_ID, VW_POLL_FRAME_2, 8);
    vwLastPoll[bus] = millis();
}

// Pacifica BPCM wake: one 12 V pulse via the external high-side switch on
// PIN_PAC_WAKE. No-op (log only) when PIN_PAC_WAKE < 0 - the board has no wake
// GPIO wired and the BPCM must be woken by other means.
void CANManager::pacificaWake()
{
#if (PIN_PAC_WAKE >= 0)
    pinMode(PIN_PAC_WAKE, OUTPUT);
    digitalWrite(PIN_PAC_WAKE, PAC_WAKE_ACTIVE);
    delay(PAC_WAKE_PULSE_MS);
    digitalWrite(PIN_PAC_WAKE, !PAC_WAKE_ACTIVE);
    Logger::info("Pacifica: BPCM wake pulse on GPIO%d (%dms)", PIN_PAC_WAKE, PAC_WAKE_PULSE_MS);
#else
    Logger::info("Pacifica: no wake GPIO (PIN_PAC_WAKE unset); wake the BPCM externally");
#endif
}

void CANManager::sendFrame(int bus, uint32_t id, const uint8_t *data, uint8_t len, bool extended)
{
    if (!running)
        return;
    if (bus < 0 || bus >= MAX_CAN_BUSES || !backends[bus])
        return;

    CanFrame f;
    f.id       = id;
    f.extended = extended;
    f.len      = (len <= 8) ? len : 8;
    memset(f.data, 0, sizeof(f.data));
    memcpy(f.data, data, f.len);

    // transmit() returns false only if the controller was not in a transmittable
    // state (e.g. bus-off) - in which case nothing went out, so skip the WiFi
    // log too, matching the pre-refactor early-return behaviour.
    if (!backends[bus]->transmit(f))
        return;
    wifiLogCAN((uint8_t)bus, id, f.data, f.len);
}

// Stop transmitting the pack-derived SimpBMS frames (0x373 cell summary,
// 0x355 SoC, 0x356 V/I/T) once the pack data is older than this. A brief CAN
// bus-off blip recovers well within this window, so consumers ride through it
// on last-good; a genuine prolonged loss goes silent and lets their staleness
// watchdogs grey out honestly instead of us freezing a stale value on the bus.
static constexpr uint32_t PACK_STALE_TX_MS = 3000;

void CANManager::sendBatterySummary()
{
    if (!running)
        return;
    // No external device on the vehicle bus means nothing ACKs these frames; the
    // controller then walks to bus-off. Stay silent until a vehicle/charger frame
    // is seen (externalDeviceSeen; CSC traffic does not count).
    if (!hasExternalDevice())
        return;
    const int vbus = settings.vehicleBus;   // Victron/SimpBMS frames go on the vehicle bus
    float packV   = bms.getPackVoltage();
    float lowC    = bms.getLowCellVolt();
    float highC   = bms.getHighCellVolt();
    float avgT    = bms.getAvgTemperature();
    bool  faulted = bms.isFaultedState();
    bool  packStale = (bms.packDataAgeMs() > PACK_STALE_TX_MS);
    // Series-cell count for scaling the per-cell setpoints to pack voltage limits
    // (0x351). This must be the number of CELLS in series (~120), derived from the
    // detected pool - NOT the module count. The pool HOLDs its last-good count
    // through a dropout, so this stays stable. Falls back to the configured
    // numSeries only before any module has been seen.
    int   seriesCells = bms.getSeriesCellCount();
    if (seriesCells <= 0)
        seriesCells = settings.numSeries > 0 ? settings.numSeries : BMS_NUM_SERIES;
    // Report the pack's own SoC (detected-module based) so the vehicle-facing
    // value matches the web/console, rather than recomputing off settings.numSeries.
    float socPer  = bms.getSoCPercent();
    uint8_t data[8];
    // -------------------------------------------------------------------------
    // 0x373 - Extended SimpBMS cell/temp summary (zombieverter format)
    // bytes 0-1: min cell mV  bytes 2-3: max cell mV
    // bytes 4-5: min temp K   bytes 6-7: max temp K
    // Temperature encoding: Kelvin = C + 273  (zombieverter decodes as raw - 273)
    // Only sent when an external device is present to ACK the frame.
    // -------------------------------------------------------------------------
    uint16_t loMV  = (uint16_t)(lowC  * 1000.0f);
    uint16_t hiMV  = (uint16_t)(highC * 1000.0f);
    uint16_t minTK = (uint16_t)(bms.getLowTemperature()  + 273.0f);
    uint16_t maxTK = (uint16_t)(bms.getHighTemperature() + 273.0f);
    memset(data, 0, 8);
    data[0]=loMV&0xFF;  data[1]=(loMV>>8)&0xFF;
    data[2]=hiMV&0xFF;  data[3]=(hiMV>>8)&0xFF;
    data[4]=minTK&0xFF; data[5]=(minTK>>8)&0xFF;
    data[6]=maxTK&0xFF; data[7]=(maxTK>>8)&0xFF;
    if (!packStale)
        sendFrame(vbus, 0x373, data, 8);

    // 0x351 - charge/discharge voltage limits. Per-cell setpoint * series cells.
    int16_t cvh = (int16_t)(settings.OverVSetpoint  * seriesCells * 10.0f);
    int16_t cvl = (int16_t)(settings.UnderVSetpoint * seriesCells * 10.0f);
    int16_t ccl = 500, dcl = 1000;
    data[0]=cvh&0xFF; data[1]=(cvh>>8)&0xFF; data[2]=ccl&0xFF; data[3]=(ccl>>8)&0xFF;
    data[4]=dcl&0xFF; data[5]=(dcl>>8)&0xFF; data[6]=cvl&0xFF; data[7]=(cvl>>8)&0xFF;
    sendFrame(vbus, 0x351, data, 8);
    // 0x355
    uint16_t soc16 = (uint16_t)socPer; uint16_t soh = 100;
    uint32_t socEx = (uint32_t)(socPer * 100.0f);
    memset(data,0,8);
    data[0]=soc16&0xFF; data[1]=(soc16>>8)&0xFF; data[2]=soh&0xFF; data[3]=(soh>>8)&0xFF;
    data[4]=socEx&0xFF; data[5]=(socEx>>8)&0xFF; data[6]=(socEx>>16)&0xFF; data[7]=(socEx>>24)&0xFF;
    if (!packStale)
        sendFrame(vbus, 0x355, data, 8);
    // 0x356
    int16_t pv10=(int16_t)(packV*100.0f), curr10=(int16_t)(canCurrentA*10.0f), t10=(int16_t)(avgT*10.0f);
    memset(data,0,8);
    data[0]=pv10&0xFF; data[1]=(pv10>>8)&0xFF; data[2]=curr10&0xFF; data[3]=(curr10>>8)&0xFF;
    data[4]=t10&0xFF;  data[5]=(t10>>8)&0xFF;
    if (!packStale)
        sendFrame(vbus, 0x356, data, 8);
    // 0x35A
    memset(data,0,8);
    if (highC > settings.OverVSetpoint  - 0.05f)
        data[0] |= 0x04;
    if (lowC  < settings.UnderVSetpoint + 0.05f)
        data[0] |= 0x08;
    if (faulted)
        data[1] |= 0x04;
    sendFrame(vbus, 0x35A, data, 8);
    // 0x35E
    const char *mfr = "BMWI3BMS"; memset(data,0x20,8);
    for (int i=0;i<8;i++)
        data[i]=mfr[i];
    sendFrame(vbus, 0x35E, data, 8);
    // 0x35F
    memset(data,0,8); data[0]='L'; data[1]='I'; data[4]=0x01;
    sendFrame(vbus, 0x35F, data, 8);
    Logger::debug("CAN TX: packV=%.2fV SoC=%d%%", packV, (int)socPer);
}
