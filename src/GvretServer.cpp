// =============================================================================
// GvretServer.cpp - GVRET network server for SavvyCAN (see GvretServer.h).
//
// Wire protocol per SavvyCAN 220-1 source:
//   discovery  <- connectionwindow.cpp (listens on UDP 17222, records sender IP)
//   handshake  <- gvretserial.cpp (TCP 23: E7 E7 then F1-framed commands)
//   frame fmt  <- BUILD_CAN_FRAME: F1 00 ts[4] id[4] (bus<<4|dlc) data[dlc] 00
// =============================================================================
#include "GvretServer.h"
#include "board_config.h"   // kNumBuses, CAN_BAUD_RATE
#include "Logger.h"
#include <string.h>

// ---- GVRET command bytes SavvyCAN sends to us (F1 <cmd> [args]) ----
#define GV_BUILD_FRAME    0x00
#define GV_TIME_SYNC      0x01
#define GV_SET_DIGOUT     0x04   // 1-byte payload (ignored)
#define GV_SETUP_CANBUS   0x05   // baud0[4] baud1[4] 00  (9 payload bytes)
#define GV_GET_PARAMS     0x06
#define GV_GET_DEVINFO    0x07
#define GV_SET_SWMODE     0x08   // 1-byte payload (ignored)
#define GV_KEEPALIVE      0x09   // comm-validation ping; MUST be echoed
#define GV_SET_SYSTYPE    0x0A   // 1-byte payload (ignored)
#define GV_GET_NUMBUSES   0x0C
#define GV_GET_EXTBUSES   0x0D
#define GV_SET_EXTBUSES   0x0E   // 12 payload bytes + 00  (13 total)
#define GV_BUILD_FRAME_FD 0x14   // FD outbound frame: same header, len & 0x7F

void GvretServer::begin()
{
    tcp_.begin();
    tcp_.setNoDelay(true);
    udp_.begin(17222);
    running_        = true;
    connected_      = false;
    rHead_ = rTail_ = 0;
    lastAnnounceMs_ = 0;
    Logger::console("GVRET: TCP :23 (SavvyCAN), UDP announce :17222");
}

void GvretServer::stop()
{
    if (connected_) { client_.stop(); connected_ = false; }
    tcp_.end();
    udp_.stop();
    running_ = false;
}

// ---------------------------------------------------------------------------
// UDP announce - broadcast so SavvyCAN auto-discovers us (payload ignored by it).
// ---------------------------------------------------------------------------
void GvretServer::announce()
{
    udp_.beginPacket(IPAddress(255, 255, 255, 255), 17222);
    const char *idstr = "PolyBMS";
    udp_.write((const uint8_t *)idstr, strlen(idstr));
    udp_.endPacket();
}

void GvretServer::loop()
{
    if (!running_)
        return;

    uint32_t now = millis();
    if (now - lastAnnounceMs_ >= 1000) { lastAnnounceMs_ = now; announce(); }

    serviceClient();
    if (connected_)
        drainRing();
}

// ---------------------------------------------------------------------------
// TCP accept + inbound command parse (single task: loop()).
// ---------------------------------------------------------------------------
void GvretServer::serviceClient()
{
    if (!connected_) {
        client_ = tcp_.accept();        // invalid (falsy) when nothing is waiting
        if (client_) {
            connected_ = true;
            client_.setNoDelay(true);
            rxState_   = RX_IDLE;
            Logger::info("GVRET: SavvyCAN connected from %s",
                         client_.remoteIP().toString().c_str());
        }
        return;
    }
    if (!client_.connected()) {
        client_.stop();
        connected_ = false;
        Logger::info("GVRET: SavvyCAN disconnected");
        return;
    }
    while (client_.available())
        handleByte((uint8_t)client_.read());
}

// ---------------------------------------------------------------------------
// Byte-at-a-time GVRET command parser. SavvyCAN sends E7 E7 (binary mode) then
// F1 <cmd> [args]; we reply F1 <cmd> <payload> for the requests it makes.
// ---------------------------------------------------------------------------
void GvretServer::handleByte(uint8_t b)
{
    switch (rxState_) {
    case RX_IDLE:
        if (b == 0xF1)
            rxState_ = RX_CMD;  // else ignore (E7 binary-mode bytes)
        break;
    case RX_CMD:
        dispatch(b);
        break;
    case RX_SKIP:
        if (--rxSkip_ <= 0)
            rxState_ = RX_IDLE;
        break;
    case RX_FRAME_HDR:
        // Inbound (PC->device) BUILD_CAN_FRAME from SavvyCAN's piSendFrame():
        //   F1 00 id[4] bus[1] len[1] data[len] 00
        // so the 6-byte header is id[4], bus, len - NOT id[4]+len. (The earlier
        // 5-byte read took the bus byte as the length, which for bus 0 gave DLC
        // 0 and then re-parsed len/data/terminator as fresh F1 commands.) We are
        // a listen-only snoop, so the frame is dropped; we only consume it to
        // stay in sync. Skip the data plus the trailing terminator byte.
        rxHdr_[rxHdrPos_++] = b;
        if (rxHdrPos_ >= 6) {
            int len  = rxHdr_[5] & (rxFrameFd_ ? 0x7F : 0x0F);
            rxSkip_  = len + 1;            // data bytes + trailing 0x00
            rxState_ = RX_FRAME_DATA;
        }
        break;
    case RX_FRAME_DATA:
        if (--rxSkip_ <= 0)
            rxState_ = RX_IDLE;
        break;
    }
}

void GvretServer::dispatch(uint8_t cmd)
{
    switch (cmd) {
    case GV_TIME_SYNC: {
        uint32_t ts = micros();
        uint8_t r[6] = { 0xF1, GV_TIME_SYNC,
                         (uint8_t)(ts), (uint8_t)(ts >> 8),
                         (uint8_t)(ts >> 16), (uint8_t)(ts >> 24) };
        send(r, 6);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_GET_PARAMS: {
        uint32_t baud = CAN_BAUD_RATE;
        uint8_t  en1  = (kNumBuses > 1) ? 0x11 : 0x00;   // enabled|listen-only<<4
        uint32_t b1   = (kNumBuses > 1) ? CAN_BAUD_RATE : 0;
        uint8_t r[12] = { 0xF1, GV_GET_PARAMS,
                          0x11,                                  // can0 enabled + listen-only
                          (uint8_t)baud, (uint8_t)(baud >> 8), (uint8_t)(baud >> 16), (uint8_t)(baud >> 24),
                          en1,
                          (uint8_t)b1, (uint8_t)(b1 >> 8), (uint8_t)(b1 >> 16), (uint8_t)(b1 >> 24) };
        send(r, 12);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_GET_DEVINFO: {
        uint8_t r[8] = { 0xF1, GV_GET_DEVINFO,
                         0x01, 0x00,    // build number
                         0x00,          // eeprom version
                         0x00,          // file type
                         0x00,          // auto-log
                         0x00 };        // single-wire
        send(r, 8);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_KEEPALIVE: {               // comm-validation: echo or SavvyCAN drops us
        uint8_t r[2] = { 0xF1, GV_KEEPALIVE };
        send(r, 2);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_GET_NUMBUSES: {
        uint8_t r[3] = { 0xF1, GV_GET_NUMBUSES, (uint8_t)kNumBuses };
        send(r, 3);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_GET_EXTBUSES: {            // no SWCAN / LIN -> all zero
        uint8_t r[17] = { 0xF1, GV_GET_EXTBUSES };
        send(r, 17);
        rxState_ = RX_IDLE;
        break;
    }
    case GV_BUILD_FRAME:             // inbound frame from SavvyCAN: parse to stay in sync
        rxFrameFd_ = false;
        rxHdrPos_  = 0;
        rxState_   = RX_FRAME_HDR;
        break;
    case GV_BUILD_FRAME_FD:          // inbound FD frame: same header, len masked 0x7F
        rxFrameFd_ = true;
        rxHdrPos_  = 0;
        rxState_   = RX_FRAME_HDR;
        break;
    case GV_SET_DIGOUT:
    case GV_SET_SWMODE:
    case GV_SET_SYSTYPE:
        rxSkip_  = 1;
        rxState_ = RX_SKIP;
        break;
    case GV_SETUP_CANBUS:            // baud0[4] baud1[4] 00
        rxSkip_  = 9;
        rxState_ = RX_SKIP;
        break;
    case GV_SET_EXTBUSES:            // 12 bytes + trailing 00
        rxSkip_  = 13;
        rxState_ = RX_SKIP;
        break;
    default:                         // unknown: best-effort resync
        rxState_ = RX_IDLE;
        break;
    }
}

void GvretServer::send(const uint8_t *buf, int n)
{
    if (connected_)
        client_.write(buf, n);
}

// ---------------------------------------------------------------------------
// Frame enqueue (any task) + drain/encode (loop task only).
// ---------------------------------------------------------------------------
void GvretServer::pushFrame(uint8_t bus, uint32_t id, const uint8_t *data,
                            uint8_t len, bool extended)
{
    if (!connected_)
        return;
    uint8_t dlc = (len > 8) ? 8 : len;

    portENTER_CRITICAL(&mux_);
    int next = (rHead_ + 1) % RING;
    if (next != rTail_) {            // drop on full
        GFrame &f = ring_[rHead_];
        f.id  = id;
        f.ts  = micros();
        f.len = dlc;
        f.bus = bus;
        f.ext = extended ? 1 : 0;
        memcpy(f.data, data, dlc);
        rHead_ = next;
    }
    portEXIT_CRITICAL(&mux_);
}

void GvretServer::drainRing()
{
    while (rTail_ != rHead_) {
        writeFrame(ring_[rTail_]);
        rTail_ = (rTail_ + 1) % RING;
    }
}

void GvretServer::writeFrame(const GFrame &f)
{
    uint32_t eid = f.ext ? (f.id | 0x80000000U) : f.id;
    uint8_t buf[2 + 4 + 4 + 1 + 8 + 1];
    int i = 0;
    buf[i++] = 0xF1;
    buf[i++] = GV_BUILD_FRAME;
    buf[i++] = (uint8_t)(f.ts);
    buf[i++] = (uint8_t)(f.ts >> 8);
    buf[i++] = (uint8_t)(f.ts >> 16);
    buf[i++] = (uint8_t)(f.ts >> 24);
    buf[i++] = (uint8_t)(eid);
    buf[i++] = (uint8_t)(eid >> 8);
    buf[i++] = (uint8_t)(eid >> 16);
    buf[i++] = (uint8_t)(eid >> 24);
    buf[i++] = (uint8_t)(((f.bus & 0x0F) << 4) | (f.len & 0x0F));
    for (int k = 0; k < f.len; k++)
        buf[i++] = f.data[k];
    buf[i++] = 0;                    // trailing byte
    send(buf, i);
}
