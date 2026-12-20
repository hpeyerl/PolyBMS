#pragma once
// =============================================================================
// Fiat500eProtocol.h - Fiat 500e (1st gen) internal CSC bus frame decoding
//
// Pure functions + a small ISO-TP reassembler: no Arduino, FreeRTOS or TWAI
// calls, so everything here can be unit-tested on the host.
//
// SCAFFOLD / WORK IN PROGRESS. The cell decode and the UDS/ISO-TP framing are
// known from Peterson's (github peperast) reverse-engineering of the 500e
// internal bus (Fiat500E_BMS_reverseEng); temperature and balance bytes are
// NOT yet identified (the available capture was only ~34 s - too short for a
// real temperature to move). Those are left as TODOs below for Peterson.
//
// This is a clean reimplementation from the observed WIRE PROTOCOL, not a copy
// of Peterson's sketch. Scaling is provisional - retune per build.
//
// Bus: 500 kbit/s, STANDARD 11-bit IDs.
//   CSCs    0x11,0x13,..,0x21 (odd, step 2): module k = (id - 0x11) / 2, 0..8.
//   Framing ISO-TP: d[0]>>4 = type. type 1 = first frame
//           (len = ((d[0]&0x0F)<<8)|d[1], 6 payload bytes d[2..7]); type 2 =
//           consecutive (seq = d[0]&0x0F, 7 bytes d[1..7]). Reassemble to len.
//   Cells   a completed buffer whose signature is 0x71 0x07 carries cells from
//           byte FIAT_CELL_DATA_OFFSET, each 14-bit big-endian,
//           mV = raw * FIAT_CELL_SCALE + FIAT_CELL_OFFSET.
//   Cells/CSC vary: {12,10,10,10,10,10,11,12,12} = 97 total.
//
// TODO(Peterson): temperature bytes (need a capture of minutes across a real
//   temp change); balance-command frames (need a capture while balancing is
//   commanded); the 71 17 periodic response; the full UDS poll/request to drive
//   a BPCM-less pack (even IDs 0x10-0x20: 10 01 then 31 10 3C.. / 31 11 C0).
// CAN ID / scaling constants live in bms_config.h.
// =============================================================================
#include <stdint.h>
#include <string.h>
#include "bms_config.h"

// ---------------------------------------------------------------------------
// fiatCscIdToModule - map a CSC frame ID to module index 0..FIAT_MAX_MODS-1.
// Returns -1 if the ID is not a Fiat CSC (odd, 0x11..0x21).
// ---------------------------------------------------------------------------
inline int fiatCscIdToModule(uint32_t id)
{
    if (id < FIAT_CSC_ID_MIN || id > FIAT_CSC_ID_MAX)
        return -1;
    if (((id - FIAT_CSC_ID_MIN) & 1) != 0)
        return -1;  // request/other IDs are even
    return (int)((id - FIAT_CSC_ID_MIN) / 2);
}

// ---------------------------------------------------------------------------
// fiatCellCount - cells reported by module m (0..FIAT_MAX_MODS-1), 0 if out of range.
// ---------------------------------------------------------------------------
inline int fiatCellCount(int module)
{
    static const uint8_t kCells[FIAT_MAX_MODS] = { 12, 10, 10, 10, 10, 10, 11, 12, 12 };
    if (module < 0 || module >= FIAT_MAX_MODS)
        return 0;
    return kCells[module];
}

// ---------------------------------------------------------------------------
// ISO-TP reassembly state, one per CSC module. Zero-initialise before first use.
// ---------------------------------------------------------------------------
struct FiatIsoTp {
    uint8_t  buf[FIAT_ISOTP_MAX];
    uint16_t len;      // expected total length from the first frame
    uint16_t got;      // bytes reassembled so far
    uint8_t  seq;      // next expected consecutive sequence number
    bool     active;   // a first frame has been seen and is being reassembled
};

// ---------------------------------------------------------------------------
// fiatIsoTpFeed - push one CAN frame into a module's reassembly state.
// Returns true exactly once per complete multi-frame message; the assembled
// bytes are then in st.buf[0..st.len). Mirrors the sketch's seq-checked logic.
// ---------------------------------------------------------------------------
inline bool fiatIsoTpFeed(FiatIsoTp &st, const uint8_t *d, uint8_t dlc)
{
    if (dlc == 0)
        return false;
    uint8_t type = d[0] >> 4;

    if (type == 1) {                                  // first frame
        uint16_t length = (uint16_t)(((d[0] & 0x0F) << 8) | d[1]);
        st.active = (dlc == 8 && length > 6 && length <= FIAT_ISOTP_MAX);
        st.len    = length;
        st.got    = 0;
        st.seq    = 1;
        if (!st.active)
            return false;
        for (int i = 2; i < 8 && st.got < st.len; i++)
            st.buf[st.got++] = d[i];
        return st.got >= st.len;                       // tiny messages can complete here
    }

    if (type == 2) {                                  // consecutive frame
        if (!st.active)
            return false;
        if ((d[0] & 0x0F) != st.seq) { st.active = false; return false; }   // out-of-order -> drop
        st.seq = (uint8_t)((st.seq + 1) & 0x0F);
        for (int i = 1; i < dlc && st.got < st.len; i++)
            st.buf[st.got++] = d[i];
        if (st.got >= st.len) { st.active = false; return true; }
        return false;
    }

    return false;   // single frame (type 0) / flow control (type 3) not used by the CSCs
}

// ---------------------------------------------------------------------------
// fiatIsCellMessage - does a completed buffer carry cells (signature 0x71 0x07)?
// ---------------------------------------------------------------------------
inline bool fiatIsCellMessage(const uint8_t *buf, uint16_t len)
{
    return len > FIAT_CELL_DATA_OFFSET &&
           buf[0] == FIAT_CELL_SIG0 && buf[1] == FIAT_CELL_SIG1;
}

// ---------------------------------------------------------------------------
// fiatCellRaw - raw 14-bit big-endian cell value c from a completed cell buffer.
// ---------------------------------------------------------------------------
inline uint16_t fiatCellRaw(const uint8_t *buf, int c)
{
    uint16_t raw = 0;
    int base = FIAT_CELL_DATA_OFFSET * 8 + c * FIAT_CELL_BITS;
    for (int i = 0; i < FIAT_CELL_BITS; i++) {
        int bit = base + i;
        raw = (uint16_t)((raw << 1) | ((buf[bit / 8] >> (7 - (bit % 8))) & 1));
    }
    return raw;
}

// ---------------------------------------------------------------------------
// fiatDecodeCells - fill mv[] with up to maxCells millivolts for module m.
// Returns the number of cells decoded, 0 if the buffer is not a cell frame or
// is too short for module m's cell count.
// ---------------------------------------------------------------------------
inline int fiatDecodeCells(const uint8_t *buf, uint16_t len, int module,
                           uint16_t *mv, int maxCells)
{
    if (!fiatIsCellMessage(buf, len))
        return 0;
    int n = fiatCellCount(module);
    if (n <= 0 || n > maxCells)
        return 0;
    int needBits = FIAT_CELL_DATA_OFFSET * 8 + n * FIAT_CELL_BITS;
    if ((int)len * 8 < needBits)
        return 0;
    for (int c = 0; c < n; c++) {
        float v = (float)fiatCellRaw(buf, c) * FIAT_CELL_SCALE + FIAT_CELL_OFFSET;
        mv[c] = (uint16_t)(v < 0 ? 0 : v);
    }
    return n;
}
