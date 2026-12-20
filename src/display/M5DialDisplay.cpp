// =============================================================================
// M5DialDisplay.cpp - M5Stack Dial panel + encoder binding for BmsLvglUi.
//
// Panel flush + encoder wiring adapted from robertwa1974/M5Dial-BMS
// (src/Display.cpp + the encoder code in src/main.cpp).
// =============================================================================
#if defined(HAS_DISPLAY)

#include "M5DialDisplay.h"
#include "Screenshot.h"
#include "Logger.h"
#include "bms_config.h"     // EEPROMSettings / settingsSave (WiFi long-press)
#include <M5Unified.h>
#include <lvgl.h>

extern EEPROMSettings settings;

// ---- Encoder pins (M5 Dial) ----
#define ENC_A_PIN    40
#define ENC_B_PIN    41
#define ENC_BTN_PIN  42
#define ENC_STEPS_PER_DETENT  2       // mechanical detent = 2 quadrature counts
#define BTN_LONG_MS  800

// ---- LVGL draw plumbing ----
static lv_disp_draw_buf_t s_drawBuf;
static lv_color_t         s_buf1[240 * 20];
static lv_color_t         s_buf2[240 * 20];
static lv_disp_drv_t      s_dispDrv;

// ---- Encoder ISR state (single Dial instance -> file-static) ----
static volatile int s_encCount = 0;

static void IRAM_ATTR encIsr()
{
    // On an A edge, B level gives direction.
    if (digitalRead(ENC_B_PIN) == digitalRead(ENC_A_PIN))
        s_encCount++;
    else
        s_encCount--;
}

static void lvglFlush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *colors)
{
    int32_t w = area->x2 - area->x1 + 1;
    int32_t h = area->y2 - area->y1 + 1;
    M5.Display.startWrite();
    M5.Display.setAddrWindow(area->x1, area->y1, w, h);
    M5.Display.writePixels((lgfx::rgb565_t *)colors, w * h);
    M5.Display.endWrite();
    lv_disp_flush_ready(drv);
}

bool M5DialDisplay::begin()
{
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setRotation(0);
    M5.Display.setBrightness(180);

    lv_init();
    lv_disp_draw_buf_init(&s_drawBuf, s_buf1, s_buf2, 240 * 20);

    lv_disp_drv_init(&s_dispDrv);
    s_dispDrv.hor_res  = 240;
    s_dispDrv.ver_res  = 240;
    s_dispDrv.flush_cb = lvglFlush;
    s_dispDrv.draw_buf = &s_drawBuf;
    if (!lv_disp_drv_register(&s_dispDrv)) {
        Logger::error("M5Dial: LVGL display driver registration failed");
        return false;
    }

    ui_.buildAll();

    // Encoder: A-edge interrupt for rotation, button polled in tick().
    pinMode(ENC_A_PIN, INPUT_PULLUP);
    pinMode(ENC_B_PIN, INPUT_PULLUP);
    pinMode(ENC_BTN_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), encIsr, CHANGE);

    initialized_  = true;
    lastLvglTick_ = millis();
    Logger::info("M5Dial display initialized (240x240)");
    return true;
}

void M5DialDisplay::tick()
{
    if (!initialized_)
        return;

    uint32_t now = millis();

    uint32_t elapsed = now - lastLvglTick_;
    if (elapsed > 0) { lv_tick_inc(elapsed); lastLvglTick_ = now; }

    // Rotation -> page nav (one page per detent).
    int step = s_encCount / ENC_STEPS_PER_DETENT;
    int delta = step - lastEncStep_;
    if (delta != 0) {
        lastEncStep_ = step;
        if (delta > 0)
            for (int i = 0; i < delta; i++)
                ui_.nextPage();
        else
            for (int i = 0; i < -delta; i++)
                ui_.prevPage();
    }

    // Button (active low): short press -> pack page.
    bool btn = (digitalRead(ENC_BTN_PIN) == LOW);
    if (btn && !btnPrev_) {
        btnDownMs_ = now;
    } else if (!btn && btnPrev_) {
        if (now - btnDownMs_ < BTN_LONG_MS) {
            ui_.homePage();                 // short press -> pack page
        } else {
            // Long press -> toggle WiFi-at-boot, save, and reboot to apply
            // (WiFiManager has begin() but no stop, so a restart is how the
            // console's WIFI= command applies it too). The pack page advertises
            // this as "Hold=WiFi toggle".
            settings.wifiEnabled = settings.wifiEnabled ? 0 : 1;
            settingsSave(settings);
            const char *msg = settings.wifiEnabled ? "WiFi ON\nrebooting" : "WiFi OFF\nrebooting";
            M5.Display.fillScreen(TFT_BLACK);
            M5.Display.setTextColor(TFT_WHITE);
            M5.Display.setTextDatum(middle_center);
            M5.Display.drawString(settings.wifiEnabled ? "WiFi ON" : "WiFi OFF", 120, 110);
            M5.Display.drawString("rebooting...", 120, 140);
            Logger::console("Dial: %s", msg);
            delay(900);
            esp_restart();
        }
    }
    btnPrev_ = btn;

    // Refresh live data ~4 Hz.
    if (now - lastRefresh_ >= 250) { lastRefresh_ = now; ui_.markDirty(); }

    ui_.serviceDirty();
    lv_task_handler();

    // Capture a screenshot if the web handler asked for one (LVGL-safe here).
    screenshotService();
}

void M5DialDisplay::showStartup(const char *msg) { ui_.showStartup(msg); }
void M5DialDisplay::markDirty()                  { ui_.markDirty(); }

#endif // HAS_DISPLAY
