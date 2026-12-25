#pragma once
// =============================================================================
// SdoServer.h - CANopen-style SDO server (node 5).
//
// Request-response only (never broadcasts): an SDO client reads these objects
// on demand, so idle bus load is zero. Requests arrive on 0x605, responses go
// out on 0x585 (the vehicle bus).
//
// Object dictionary:
//   0x2000  Topology        RECORD, expedited  (module/cell/temp counts)
//   0x2002  Pack Summary    DOMAIN, segmented  (36-byte packed struct)
//   0x2010  Cell Voltages   DOMAIN, segmented  (total_cells x U16 LE mV)
//   0x2011  Temperatures    DOMAIN, segmented  (total_temps x I16 LE 0.1C)
//   0x2020  Pack Detail     DOMAIN, segmented  (one coherent per-module snapshot)
//   0x2021  Names           DOMAIN, segmented  (source + per-module labels)
// Everything is sized off the runtime module count, so the same code serves
// any series count with no changes.
//
// INVARIANT (front/rear CSC tagging depends on it): a record's source_id is
// getBus() - the SAME number PolyBMS reports as "bus" over HTTP today. It is
// never renumbered.
// =============================================================================
#include <stdint.h>
#include "bms_config.h"
#include "model/BMSModule.h"     // BMS_MAX_CELLS / BMS_MAX_TEMPS
#include "pool/pool_config.h"    // BMS_MAX_MODULES (pool capacity)
#include "can/ICanBackend.h"     // CanFrame (not used directly; kept for parity)

// Largest segmented object is Pack Detail (0x2020): an 8-byte header plus a
// per-module record of 8 + 2*temps + 2*cells for every pool slot at max
// geometry. This dominates the cell/temp/names objects, so it sizes the buffer.
#define SDO_BUF_MAX  (8 + BMS_MAX_MODULES * (8 + 2 * BMS_MAX_TEMPS + 2 * BMS_MAX_CELLS))

class SdoServer {
public:
    SdoServer();

    // Handle one SDO request frame (COB-ID 0x605). Emits one 0x585 response.
    // Called from the CAN RX task when a vehicle-bus 0x605 frame arrives.
    void handleRequest(const uint8_t *data, uint8_t len);

private:
    // In-flight segmented-upload state (single client, single transfer).
    uint8_t  buf_[SDO_BUF_MAX];
    uint16_t bufLen_;
    uint16_t bufPos_;
    bool     toggle_;
    bool     active_;
    uint16_t curIndex_;
    uint8_t  curSub_;

    void handleInitiateUpload(uint16_t index, uint8_t sub);
    void handleUploadSegment(uint8_t cmd);

    // Object builders. Return byte count written (0 = no such object/subindex).
    uint8_t  buildTopologyScalar(uint8_t sub, uint8_t out[4]);
    uint16_t buildSummary(uint8_t *out);
    uint16_t buildCells(uint8_t *out);
    uint16_t buildTemps(uint8_t *out);
    uint16_t buildPackDetail(uint8_t *out);   // 0x2020 - coherent per-module snapshot
    uint16_t buildNames(uint8_t *out);        // 0x2021 - source + per-module labels

    // Response emitters (all send on the vehicle bus at 0x585).
    void send(const uint8_t resp[8]);
    void sendExpedited(uint16_t index, uint8_t sub, const uint8_t *d, uint8_t n);
    void sendInitSegmented(uint16_t index, uint8_t sub, uint32_t total);
    void sendAbort(uint16_t index, uint8_t sub, uint32_t code);
};
