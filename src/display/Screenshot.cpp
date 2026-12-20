// =============================================================================
// Screenshot.cpp - LVGL snapshot -> 16bpp BMP, for the /screenshot.bmp route.
// =============================================================================
#if defined(HAS_DISPLAY)

#include "Screenshot.h"
#include "Logger.h"
#include <lvgl.h>
#include <esp_heap_caps.h>
#include <stdlib.h>
#include <string.h>

static volatile bool s_req     = false; // set by web task, cleared by service()
static volatile bool s_ready   = false;
static volatile bool s_sending = false; // a transfer is streaming from s_bmp
static uint8_t      *s_bmp     = nullptr; // full BMP (header + pixels)
static size_t        s_len     = 0;

void screenshotRequest()
{
    if (s_sending)
        return;  // don't disturb an in-flight transfer
    s_ready = false;
    s_req   = true;
}

bool screenshotReady() { return s_ready; }

const uint8_t *screenshotBeginSend(size_t *len)
{
    if (!s_ready || s_sending || !s_bmp)
        return nullptr;
    s_sending = true;           // blocks screenshotService() from freeing it
    if (len)
        *len = s_len;
    return s_bmp;
}

void screenshotEndSend()
{
    // Transfer finished (or the client dropped): release the buffer now so the
    // heap is returned immediately. On the PSRAM-less Dial, holding ~115 KB of
    // internal RAM any longer starves AsyncTCP/lwIP.
    if (s_bmp) { free(s_bmp); s_bmp = nullptr; }
    s_len     = 0;
    s_ready   = false;
    s_sending = false;
}

#if LV_USE_SNAPSHOT

static inline void putLE16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline void putLE32(uint8_t *p, uint32_t v)
{
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

// BI_BITFIELDS header: 14-byte file header + 40-byte DIB + 3x 4-byte masks.
static const uint32_t kHdr = 14 + 40 + 12;   // = 66, pixel data starts here

void screenshotService()
{
    if (s_sending)
        return;  // never free/realloc under a live transfer
    if (!s_req)
        return;
    s_req = false;

    lv_obj_t *scr = lv_scr_act();
    if (!scr)
        return;

    // Drop any prior capture that was never sent before taking a new one.
    if (s_bmp) { free(s_bmp); s_bmp = nullptr; s_len = 0; s_ready = false; }

    uint32_t need = lv_snapshot_buf_size_needed(scr, LV_IMG_CF_TRUE_COLOR);
    if (need == 0) { Logger::error("screenshot: zero buffer size"); return; }

    size_t total = kHdr + need;
    // Prefer PSRAM; fall back to internal heap on PSRAM-less parts (StampS3).
    uint8_t *bmp = (uint8_t *)heap_caps_malloc(total, MALLOC_CAP_SPIRAM);
    if (!bmp)
        bmp = (uint8_t *)malloc(total);
    if (!bmp) { Logger::error("screenshot: alloc %u failed", (unsigned)total); return; }

    // Snapshot writes RGB565 pixels straight into the buffer after the header.
    lv_img_dsc_t dsc;
    memset(&dsc, 0, sizeof(dsc));
    lv_res_t r = lv_snapshot_take_to_buf(scr, LV_IMG_CF_TRUE_COLOR, &dsc,
                                         bmp + kHdr, need);
    if (r != LV_RES_OK) {
        free(bmp);
        Logger::error("screenshot: lv_snapshot failed (%d)", (int)r);
        return;
    }

    uint32_t w = dsc.header.w, h = dsc.header.h;

    // File header
    memset(bmp, 0, kHdr);
    bmp[0] = 'B'; bmp[1] = 'M';
    putLE32(bmp + 2, (uint32_t)total);     // file size
    putLE32(bmp + 10, kHdr);               // pixel data offset
    // DIB (BITMAPINFOHEADER)
    putLE32(bmp + 14, 40);                 // header size
    putLE32(bmp + 18, w);                  // width
    putLE32(bmp + 22, (uint32_t)(-(int32_t)h)); // negative = top-down rows
    putLE16(bmp + 26, 1);                  // planes
    putLE16(bmp + 28, 16);                 // bpp
    putLE32(bmp + 30, 3);                  // BI_BITFIELDS
    putLE32(bmp + 34, need);               // image size
    // RGB565 channel masks (LV_COLOR_16_SWAP=0 -> native little-endian)
    putLE32(bmp + 54, 0xF800);             // red
    putLE32(bmp + 58, 0x07E0);             // green
    putLE32(bmp + 62, 0x001F);             // blue

    s_bmp   = bmp;          // prior buffer already freed at the top
    s_len   = total;
    s_ready = true;
    Logger::info("screenshot: %ux%u, %u bytes", w, h, (unsigned)total);
}

#else  // !LV_USE_SNAPSHOT

void screenshotService()
{
    if (!s_req)
        return;
    s_req = false;
    Logger::error("screenshot: LV_USE_SNAPSHOT not enabled in this build");
}

#endif // LV_USE_SNAPSHOT

#endif // HAS_DISPLAY
