// =============================================================================
// PolyBMS M5Dial LVGL simulator (host, headless).
//
// Compiles the REAL src/display/BmsLvglUi.cpp + lib/bms-core against LVGL on
// Linux, renders a chosen page into a 240x240 RGB565 buffer, and writes a BMP.
// Pixels outside the inscribed circle (the round bezel) are darkened so layout
// that falls off the glass is obvious. Purpose: iterate the round-panel layout
// without flashing hardware. See sim/README.md.
//
//   ./polybms_sim [pack|module|settings] [module-index]   (default: module 3)
// =============================================================================
#include <lvgl.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "BmsLvglUi.h"
#include "pool/PackManager.h"
#include "CANManager.h"
#include "WiFiManager.h"
#include "bms_config.h"

// ---- globals the UI links against -----------------------------------------
uint32_t       g_sim_millis = 1000;   // "now" for PackManager liveness window
PackManager    bms;
CANManager     can;
WiFiManager    wifi;
EEPROMSettings settings;

// ---- headless display ------------------------------------------------------
#define HOR 240
#define VER 240
static lv_color_t s_fb[HOR * VER];    // final framebuffer (filled by flush_cb)

static void flush_cb(lv_disp_drv_t *drv, const lv_area_t *a, lv_color_t *px)
{
    for (int y = a->y1; y <= a->y2; y++)
        for (int x = a->x1; x <= a->x2; x++)
            s_fb[y * HOR + x] = px[(y - a->y1) * (a->x2 - a->x1 + 1) + (x - a->x1)];
    lv_disp_flush_ready(drv);
}

// ---- 24-bit BMP writer (bottom-up BGR), with round-bezel dimming ------------
static void write_bmp(const char *path)
{
    const int W = HOR, H = VER;
    const int row = (W * 3 + 3) & ~3;        // padded to 4 bytes
    const int img = row * H;
    uint8_t hdr[54] = {0};
    hdr[0]='B'; hdr[1]='M';
    uint32_t fsz = 54 + img;
    memcpy(&hdr[2], &fsz, 4);
    uint32_t off = 54; memcpy(&hdr[10], &off, 4);
    uint32_t ihsz = 40; memcpy(&hdr[14], &ihsz, 4);
    int32_t w = W, h = H; memcpy(&hdr[18], &w, 4); memcpy(&hdr[22], &h, 4);
    uint16_t planes = 1, bpp = 24; memcpy(&hdr[26], &planes, 2); memcpy(&hdr[28], &bpp, 2);
    memcpy(&hdr[34], &img, 4);

    FILE *f = fopen(path, "wb");
    if (!f) { perror("fopen"); exit(1); }
    fwrite(hdr, 1, 54, f);

    uint8_t *line = (uint8_t *)calloc(row, 1);
    const float cx = (W - 1) / 2.0f, cy = (H - 1) / 2.0f, r = W / 2.0f;
    const float PI = 3.14159265f;
    for (int y = H - 1; y >= 0; y--) {       // BMP is bottom-up
        for (int x = 0; x < W; x++) {
            uint32_t c = lv_color_to32(s_fb[y * HOR + x]);
            uint8_t R = (c >> 16) & 0xFF, G = (c >> 8) & 0xFF, B = c & 0xFF;
            float dx = x - cx, dy = y - cy;
            float d2 = dx * dx + dy * dy;
            if (d2 > r * r) { R /= 4; G /= 4; B /= 4; }               // outside bezel
            // Dashed crop ring at the bezel radius (~8 deg on / 8 off).
            float d = sqrtf(d2);
            if (d > r - 2.0f && d <= r) {
                float ang = atan2f(dy, dx) * 180.0f / PI;             // -180..180
                if (((int)((ang + 360.0f) / 8.0f)) & 1) { R = G = B = 0xC0; }
            }
            line[x * 3 + 0] = B; line[x * 3 + 1] = G; line[x * 3 + 2] = R;
        }
        fwrite(line, 1, row, f);
    }
    free(line);
    fclose(f);
    printf("wrote %s (%dx%d)\n", path, W, H);
}

// ---- mock pack data (matches the reference photo: 8 modules, 12 cells) ------
static void seed_mock()
{
    settings.numCells        = 12;
    settings.numSeries       = 8;
    settings.numParallel     = 1;
    settings.OverVSetpoint   = 4.20f;
    settings.UnderVSetpoint  = 3.00f;
    settings.balanceVoltage  = 3.80f;
    settings.balanceHyst     = 0.02f;
    settings.canInhibitEnabled = 1;
    settings.chargerHeartbeatID = 0x18E;
    settings.IgnoreTempThresh = -40.0f;

    // Cell pattern from the photo (C1..C12), volts.
    const float cells[12] = {
        3.738f, 3.733f, 3.749f, 3.766f, 3.739f, 3.734f,
        3.750f, 3.745f, 3.740f, 3.735f, 3.751f, 3.746f
    };
    for (int m = 0; m < 8; m++) {
        int h = bms.upsertModule(/*sourceId(bus)=*/0, /*localIndex(addr)=*/m, 12, 2);
        for (int c = 0; c < 12; c++) bms.setCell(h, c, cells[c] + 0.001f * (m - 3));
        bms.setTemp(h, 0, 24.1f);
        bms.setTemp(h, 1, 24.3f);
        bms.markSeen(h, g_sim_millis);          // within the 3 s liveness window
        bms.setBalanceMask(h, (1u << 3) | (1u << 9));  // C4 + C10 bleeding (cyan)
    }
    bms.recomputePack();                        // sets exists + per-module voltage
}

int main(int argc, char **argv)
{
    const char *page = (argc > 1) ? argv[1] : "module";
    int modIdx       = (argc > 2) ? atoi(argv[2]) : 3;

    lv_init();
    seed_mock();

    static lv_disp_draw_buf_t draw_buf;
    static lv_color_t lvbuf[HOR * VER];
    lv_disp_draw_buf_init(&draw_buf, lvbuf, NULL, HOR * VER);

    static lv_disp_drv_t drv;
    lv_disp_drv_init(&drv);
    drv.hor_res  = HOR;
    drv.ver_res  = VER;
    drv.flush_cb = flush_cb;
    drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&drv);

    BmsLvglUi ui;
    ui.buildAll();
    ui.serviceDirty();                          // pack page; establishes numLive_

    int steps = 0;                              // 0 = pack
    if (!strcmp(page, "settings")) steps = 8 + 1;   // numLive + 1
    else if (!strcmp(page, "module")) steps = modIdx;
    for (int i = 0; i < steps; i++) ui.nextPage();
    ui.serviceDirty();

    for (int i = 0; i < 30; i++) { lv_tick_inc(16); lv_timer_handler(); }

    char out[128];
    if (!strcmp(page, "module")) snprintf(out, sizeof(out), "sim/out-module%d.bmp", modIdx);
    else                         snprintf(out, sizeof(out), "sim/out-%s.bmp", page);
    write_bmp(out);
    return 0;
}
