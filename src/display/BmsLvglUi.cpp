// =============================================================================
// BmsLvglUi.cpp - board-neutral LVGL pages for the BMS.
//
// Ported from robertwa1974/M5Dial-BMS (src/Display.cpp). The page/widget layout
// and styling are his; the data plumbing is rewired from BMSModuleManager
// (fixed 1..N addresses) onto PolyBMS's PackManager (live module HANDLES).
//
// Pages:  0 = pack summary (SoC arc, V, Lo/Hi/dV, temp, mods, WiFi)
//         1..numLive = per-module detail (cell bars/voltages, temps, faults)
//         numLive+1  = settings/status
// =============================================================================
#if defined(HAS_DISPLAY)

#include "BmsLvglUi.h"
#include "bms_config.h"
#include "pool/PackManager.h"
#include "model/BMSModule.h"
#include "CANManager.h"
#include "WiFiManager.h"
#include "Logger.h"
#include <lvgl.h>

extern PackManager   bms;
extern CANManager    can;
extern WiFiManager   wifi;
extern EEPROMSettings settings;

#define MAX_CELLS_DISPLAY 12

// ---------------------------------------------------------------------------
// Page object tables (single UI instance -> file-static, as in the original)
// ---------------------------------------------------------------------------
static struct {
    lv_obj_t *screen;
    lv_obj_t *arc;
    lv_obj_t *voltLabel;
    lv_obj_t *socLabel;
    lv_obj_t *loLabel;
    lv_obj_t *hiLabel;
    lv_obj_t *deltaLabel;
    lv_obj_t *tempLabel;
    lv_obj_t *modLabel;
    lv_obj_t *ipLabel;
    lv_obj_t *faultLabel;
} packPage;

static struct {
    lv_obj_t *screen;
    lv_obj_t *titleLabel;
    lv_obj_t *cellLabel[MAX_CELLS_DISPLAY];
    lv_obj_t *cellValLabel[MAX_CELLS_DISPLAY];
    lv_obj_t *tempLabel;
    lv_obj_t *faultBadge;   // retired (folded into navLabel); kept for ABI clarity
    lv_obj_t *navLabel;
} modPage;

static struct {
    lv_obj_t *screen;
    lv_obj_t *textLabel;
} settPage;

// ---------------------------------------------------------------------------
// Styles
// ---------------------------------------------------------------------------
static lv_style_t styleSmall, styleMid, styleLarge, styleBig;
static lv_style_t styleBarBg, styleBarOk, styleBarWarn, styleBarErr;
static bool stylesCreated = false;

static void createStyles()
{
    if (stylesCreated)
        return;
    stylesCreated = true;

    lv_style_init(&styleSmall);
    lv_style_set_text_font(&styleSmall, &lv_font_montserrat_12);
    lv_style_set_text_color(&styleSmall, lv_color_hex(0x94A3B8));

    lv_style_init(&styleMid);
    lv_style_set_text_font(&styleMid, &lv_font_montserrat_16);
    lv_style_set_text_color(&styleMid, lv_color_hex(0xF1F5F9));

    lv_style_init(&styleLarge);
    lv_style_set_text_font(&styleLarge, &lv_font_montserrat_20);
    lv_style_set_text_color(&styleLarge, lv_color_hex(0xFFFFFF));

    lv_style_init(&styleBig);
    lv_style_set_text_font(&styleBig, &lv_font_montserrat_28);
    lv_style_set_text_color(&styleBig, lv_color_hex(0xFFFFFF));

    lv_style_init(&styleBarBg);
    lv_style_set_bg_color(&styleBarBg, lv_color_hex(0x1E293B));
    lv_style_set_radius(&styleBarBg, 4);

    lv_style_init(&styleBarOk);
    lv_style_set_bg_color(&styleBarOk, lv_color_hex(0x22C55E));

    lv_style_init(&styleBarWarn);
    lv_style_set_bg_color(&styleBarWarn, lv_color_hex(0xF59E0B));

    lv_style_init(&styleBarErr);
    lv_style_set_bg_color(&styleBarErr, lv_color_hex(0xEF4444));
}

// ---------------------------------------------------------------------------
// buildAll / navigation
// ---------------------------------------------------------------------------
void BmsLvglUi::buildAll()
{
    createStyles();

    lv_obj_t *defScr = lv_scr_act();
    lv_obj_set_style_bg_color(defScr, lv_color_hex(0x0F172A), 0);

    buildPackPage();
    buildModulePage();
    buildSettingsPage();

    lv_scr_load(packPage.screen);
    currentPage_ = 0;
    dirty_ = true;
}

void BmsLvglUi::refreshLiveHandles()
{
    numLive_ = 0;
    int n = bms.getPoolCount();
    for (int h = 1; h <= n && numLive_ < BMSUI_MAX_LIVE; h++) {
        if (bms.getModule(h).isExisting())
            liveHandles_[numLive_++] = h;
    }
}

void BmsLvglUi::nextPage()
{
    currentPage_ = (currentPage_ + 1) % pageCount();
    dirty_ = true;
}

void BmsLvglUi::prevPage()
{
    int pc = pageCount();
    currentPage_ = (currentPage_ - 1 + pc) % pc;
    dirty_ = true;
}

void BmsLvglUi::homePage()
{
    currentPage_ = 0;
    dirty_ = true;
}

void BmsLvglUi::serviceDirty()
{
    if (!dirty_)
        return;
    dirty_ = false;

    refreshLiveHandles();
    int pc = pageCount();
    if (currentPage_ < 0 || currentPage_ >= pc)
        currentPage_ = 0;

    if (currentPage_ == 0) {
        updatePackPage();
    } else if (currentPage_ == pc - 1) {
        updateSettingsPage();
    } else {
        updateModulePage(liveHandles_[currentPage_ - 1]);
    }
}

void BmsLvglUi::showStartup(const char *msg)
{
    if (!packPage.voltLabel)
        return;
    lv_label_set_text(packPage.voltLabel, msg);
    lv_task_handler();
}

// ---------------------------------------------------------------------------
// buildPackPage
// ---------------------------------------------------------------------------
void BmsLvglUi::buildPackPage()
{
    lv_obj_t *scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *arc = lv_arc_create(scr);
    lv_obj_set_size(arc, 220, 220);
    lv_obj_align(arc, LV_ALIGN_CENTER, 0, 0);
    lv_arc_set_rotation(arc, 135);
    lv_arc_set_bg_angles(arc, 0, 270);
    lv_arc_set_value(arc, 0);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x22C55E), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(arc, 8, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x1E293B), LV_PART_MAIN);
    lv_obj_set_style_arc_width(arc, 8, LV_PART_MAIN);
    lv_obj_remove_style(arc, NULL, LV_PART_KNOB);
    lv_arc_set_mode(arc, LV_ARC_MODE_NORMAL);
    packPage.arc = arc;

    lv_obj_t *vl = lv_label_create(scr);
    lv_obj_add_style(vl, &styleBig, 0);
    lv_obj_align(vl, LV_ALIGN_CENTER, 0, -28);
    lv_label_set_text(vl, "--V");
    packPage.voltLabel = vl;

    lv_obj_t *sl = lv_label_create(scr);
    lv_obj_add_style(sl, &styleMid, 0);
    lv_obj_set_style_text_color(sl, lv_color_hex(0x38BDF8), 0);
    lv_obj_align(sl, LV_ALIGN_CENTER, 0, 10);
    lv_label_set_text(sl, "SoC --%");
    packPage.socLabel = sl;

    lv_obj_t *lo = lv_label_create(scr);
    lv_obj_add_style(lo, &styleSmall, 0);
    lv_obj_align(lo, LV_ALIGN_CENTER, -45, 38);
    lv_label_set_text(lo, "Lo: --V");
    packPage.loLabel = lo;

    lv_obj_t *hi = lv_label_create(scr);
    lv_obj_add_style(hi, &styleSmall, 0);
    lv_obj_align(hi, LV_ALIGN_CENTER, 45, 38);
    lv_label_set_text(hi, "Hi: --V");
    packPage.hiLabel = hi;

    lv_obj_t *dl = lv_label_create(scr);
    lv_obj_add_style(dl, &styleSmall, 0);
    lv_obj_align(dl, LV_ALIGN_CENTER, 0, 54);
    lv_label_set_text(dl, "dV: ---V");
    packPage.deltaLabel = dl;

    lv_obj_t *tl = lv_label_create(scr);
    lv_obj_add_style(tl, &styleSmall, 0);
    lv_obj_set_style_text_color(tl, lv_color_hex(0xFB923C), 0);
    lv_obj_align(tl, LV_ALIGN_CENTER, 0, 70);
    lv_label_set_text(tl, "Temp: --C");
    packPage.tempLabel = tl;

    lv_obj_t *ml = lv_label_create(scr);
    lv_obj_add_style(ml, &styleSmall, 0);
    lv_obj_align(ml, LV_ALIGN_CENTER, 0, 85);
    lv_label_set_text(ml, "Mods: 0");
    packPage.modLabel = ml;

    lv_obj_t *ip = lv_label_create(scr);
    lv_obj_add_style(ip, &styleSmall, 0);
    lv_obj_set_style_text_color(ip, lv_color_hex(0x64748B), 0);
    lv_obj_align(ip, LV_ALIGN_BOTTOM_MID, 0, -12);
    lv_label_set_text(ip, "Hold=WiFi");
    packPage.ipLabel = ip;

    lv_obj_t *fl = lv_label_create(scr);
    lv_obj_set_style_text_color(fl, lv_color_hex(0xEF4444), 0);
    lv_obj_add_style(fl, &styleMid, 0);
    lv_obj_align(fl, LV_ALIGN_TOP_MID, 0, 10);
    lv_label_set_text(fl, "");
    packPage.faultLabel = fl;

    packPage.screen = scr;
}

// ---------------------------------------------------------------------------
// buildModulePage - 12 cells, 2 columns x 6 rows. Cells beyond a module's
// resolved numCells are hidden at update time. (Tesla 6-cell modules populate
// the top three rows.)
// ---------------------------------------------------------------------------
void BmsLvglUi::buildModulePage()
{
    lv_obj_t *scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *tl = lv_label_create(scr);
    lv_obj_add_style(tl, &styleMid, 0);
    lv_obj_align(tl, LV_ALIGN_TOP_MID, 0, 14);
    lv_label_set_text(tl, "Module --");
    modPage.titleLabel = tl;

    // Six rows of two cells. Each row reads  <volt> cL  cR <volt>  with the
    // big voltages on the outer edges and the small cell labels paired in the
    // middle - keeps the wide centre band of the round panel and drops the
    // stacked label row + bars that used to clip at the bezel.
    //   left volt : x  6 w 74 right-aligned  (ends x 80)
    //   left lbl  : x 84 w 22 right-aligned  (ends x106) -> ~13px clear to divider
    //   right lbl : x132 w 22 left-aligned   (from x132) -> ~12px clear from divider
    //   right volt: x154 w 80 left-aligned
    const int ROW_Y[6] = {44, 69, 94, 119, 144, 169};

    // Faint grid: a vertical splitter between the left/right half of each row,
    // plus thin row separators. Created before the labels so text draws on top.
    {
        lv_obj_t *vsep = lv_obj_create(scr);
        lv_obj_remove_style_all(vsep);
        lv_obj_set_size(vsep, 2, ROW_Y[5] - ROW_Y[0] + 24);
        lv_obj_set_pos(vsep, 119, ROW_Y[0] - 2);
        lv_obj_set_style_bg_color(vsep, lv_color_hex(0x334155), 0);
        lv_obj_set_style_bg_opa(vsep, LV_OPA_COVER, 0);

        for (int r = 1; r < 6; r++) {           // separators between the 6 rows
            lv_obj_t *hsep = lv_obj_create(scr);
            lv_obj_remove_style_all(hsep);
            lv_obj_set_size(hsep, 176, 1);
            lv_obj_set_pos(hsep, 32, ROW_Y[r] - 3);
            lv_obj_set_style_bg_color(hsep, lv_color_hex(0x1E293B), 0);
            lv_obj_set_style_bg_opa(hsep, LV_OPA_COVER, 0);
        }
    }

    for (int i = 0; i < MAX_CELLS_DISPLAY; i++) {
        int col = i % 2;                 // 0 = left, 1 = right
        int y   = ROW_Y[i / 2];

        lv_obj_t *cl = lv_label_create(scr);
        lv_obj_add_style(cl, &styleSmall, 0);
        lv_obj_set_style_text_color(cl, lv_color_hex(0x94A3B8), 0);
        lv_label_set_long_mode(cl, LV_LABEL_LONG_CLIP);   // never wrap "c10".."c12"
        lv_obj_set_width(cl, 22);
        lv_obj_set_style_text_align(cl, col ? LV_TEXT_ALIGN_LEFT
                                            : LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_pos(cl, col ? 132 : 84, y + 4);        // nudge down to the volt baseline
        char clbuf[6]; snprintf(clbuf, sizeof(clbuf), "c%d", i + 1);
        lv_label_set_text(cl, clbuf);
        modPage.cellLabel[i] = cl;

        lv_obj_t *vl = lv_label_create(scr);
        lv_obj_add_style(vl, &styleLarge, 0);
        lv_label_set_long_mode(vl, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(vl, col ? 80 : 74);
        lv_obj_set_style_text_align(vl, col ? LV_TEXT_ALIGN_LEFT
                                            : LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_pos(vl, col ? 154 : 6, y);
        lv_label_set_text(vl, "-.---");
        modPage.cellValLabel[i] = vl;
    }

    lv_obj_t *tmt = lv_label_create(scr);
    lv_obj_add_style(tmt, &styleSmall, 0);
    lv_obj_set_style_text_color(tmt, lv_color_hex(0xFB923C), 0);
    lv_obj_align(tmt, LV_ALIGN_TOP_MID, 0, 190);
    lv_label_set_text(tmt, "T1:--C  T2:--C");
    modPage.tempLabel = tmt;

    // One combined status line: "Mod n/N  OK" (green) or ".. FAULT:0xXX" (red).
    lv_obj_t *nav = lv_label_create(scr);
    lv_obj_add_style(nav, &styleSmall, 0);
    lv_obj_align(nav, LV_ALIGN_TOP_MID, 0, 208);
    lv_label_set_text(nav, "Mod -/-  --");
    modPage.navLabel = nav;

    modPage.faultBadge = nullptr;        // folded into navLabel
    modPage.screen = scr;
}

// ---------------------------------------------------------------------------
// buildSettingsPage
// ---------------------------------------------------------------------------
void BmsLvglUi::buildSettingsPage()
{
    lv_obj_t *scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    lv_obj_t *lbl = lv_label_create(scr);
    lv_obj_add_style(lbl, &styleSmall, 0);
    // Centered, not top-left: on the round panel a left edge at x=20 falls
    // outside the circle on the narrow top rows (clipped "PolyBMS" -> "lyBMS").
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(lbl, LV_ALIGN_TOP_MID, 0, 30);
    lv_label_set_text(lbl, "Settings\n...");
    lv_obj_set_style_text_line_space(lbl, 5, 0);
    settPage.textLabel = lbl;
    settPage.screen    = scr;
}

// ---------------------------------------------------------------------------
// updatePackPage
// ---------------------------------------------------------------------------
void BmsLvglUi::updatePackPage()
{
    float packV = bms.getPackVoltage();
    float lowC  = bms.getLowCellVolt();
    float highC = bms.getHighCellVolt();
    float avgT  = bms.getAvgTemperature();
    bool  fault = bms.isFaultedState();
    int   nMods = bms.getNumModules();
    float socPct = bms.getSoCPercent();
    if (socPct > 100.0f)
        socPct = 100.0f;
    if (socPct < 0.0f)
        socPct = 0.0f;

    char buf[48];

    lv_arc_set_value(packPage.arc, (int)socPct);
    lv_obj_set_style_arc_color(packPage.arc,
        fault ? lv_color_hex(0xEF4444) : lv_color_hex(0x22C55E),
        LV_PART_INDICATOR);

    snprintf(buf, sizeof(buf), "%.1fV", packV);
    lv_label_set_text(packPage.voltLabel, buf);
    lv_obj_set_style_text_color(packPage.voltLabel,
        fault ? lv_color_hex(0xEF4444) : lv_color_hex(0xFFFFFF), 0);

    snprintf(buf, sizeof(buf), "SoC %d%%", (int)socPct);
    lv_label_set_text(packPage.socLabel, buf);

    snprintf(buf, sizeof(buf), "Lo:%.3fV", lowC);
    lv_label_set_text(packPage.loLabel, buf);
    snprintf(buf, sizeof(buf), "Hi:%.3fV", highC);
    lv_label_set_text(packPage.hiLabel, buf);

    float delta = highC - lowC;
    snprintf(buf, sizeof(buf), "dV:%.3fV", delta);
    lv_label_set_text(packPage.deltaLabel, buf);
    lv_obj_set_style_text_color(packPage.deltaLabel,
        delta > 0.05f ? lv_color_hex(0xF59E0B) : lv_color_hex(0x94A3B8), 0);

    snprintf(buf, sizeof(buf), "%.1fC", avgT);
    lv_label_set_text(packPage.tempLabel, buf);

    snprintf(buf, sizeof(buf), "Mods: %d", nMods);
    lv_label_set_text(packPage.modLabel, buf);

    lv_label_set_text(packPage.faultLabel, fault ? "! FAULT" : "");

    String ip = wifi.isRunning() ? wifi.getIP() : String();
    if (ip.length() > 0) {
        snprintf(buf, sizeof(buf), "%s", ip.c_str());
    } else {
        snprintf(buf, sizeof(buf), "Hold=WiFi toggle");
    }
    lv_label_set_text(packPage.ipLabel, buf);
    lv_obj_set_style_text_color(packPage.ipLabel,
        ip.length() > 0 ? lv_color_hex(0x38BDF8) : lv_color_hex(0x475569), 0);

    if (lv_scr_act() != packPage.screen)
        lv_scr_load(packPage.screen);
}

// ---------------------------------------------------------------------------
// updateModulePage - handle-indexed. Cells bleeding (balanceMask bit set) are
// tinted cyan so PolyBMS's active balancing is visible on the Dial.
// ---------------------------------------------------------------------------
void BmsLvglUi::updateModulePage(int handle)
{
    BMSModule &mod = bms.getModule(handle);
    if (!mod.isExisting()) { homePage(); return; }

    char buf[48];
    snprintf(buf, sizeof(buf), "b%d:a%d  %.2fV",
             mod.getBus(), mod.getAddress(), mod.getModuleVoltage());
    lv_label_set_text(modPage.titleLabel, buf);

    int activeCells = mod.getNumCells();
    if (activeCells > MAX_CELLS_DISPLAY)
        activeCells = MAX_CELLS_DISPLAY;
    uint16_t balMask = mod.getBalanceMask();

    for (int i = 0; i < MAX_CELLS_DISPLAY; i++) {
        if (i >= activeCells) {
            lv_obj_add_flag(modPage.cellLabel[i],    LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(modPage.cellValLabel[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(modPage.cellLabel[i],    LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(modPage.cellValLabel[i], LV_OBJ_FLAG_HIDDEN);

        float cv = mod.getCellVoltage(i);

        snprintf(buf, sizeof(buf), "%.3f", cv);
        lv_label_set_text(modPage.cellValLabel[i], buf);

        bool bleeding = (balMask >> i) & 0x1;
        lv_obj_set_style_text_color(modPage.cellValLabel[i],
            bleeding                       ? lv_color_hex(0x22D3EE) :
            (cv < settings.UnderVSetpoint) ? lv_color_hex(0xEF4444) :
            (cv > settings.OverVSetpoint)  ? lv_color_hex(0xF59E0B) :
                                             lv_color_hex(0xFFFFFF), 0);
    }

    // Suppress disconnected thermistors (read very low on BQ76PL536A).
    float t1 = mod.getTemperature(0);
    float t2 = mod.getTemperature(1);
    char t1s[10], t2s[10];
    if (t1 > settings.IgnoreTempThresh)
        snprintf(t1s, sizeof(t1s), "%.1fC", t1);
    else
        snprintf(t1s, sizeof(t1s), "--");
    if (t2 > settings.IgnoreTempThresh)
        snprintf(t2s, sizeof(t2s), "%.1fC", t2);
    else
        snprintf(t2s, sizeof(t2s), "--");
    snprintf(buf, sizeof(buf), "T1:%s  T2:%s", t1s, t2s);
    lv_label_set_text(modPage.tempLabel, buf);

    // Status line: module index + health, one centred line clear of the bezel.
    uint8_t faults = mod.getFaults() & ~0x02;   // mask CUV on unused inputs
    if (faults > 0) {
        snprintf(buf, sizeof(buf), "Mod %d/%d  FAULT:0x%02X",
                 currentPage_, numLive_, mod.getFaults());
        lv_obj_set_style_text_color(modPage.navLabel, lv_color_hex(0xEF4444), 0);
    } else {
        snprintf(buf, sizeof(buf), "Mod %d/%d  OK", currentPage_, numLive_);
        lv_obj_set_style_text_color(modPage.navLabel, lv_color_hex(0x22C55E), 0);
    }
    lv_label_set_text(modPage.navLabel, buf);

    if (lv_scr_act() != modPage.screen)
        lv_scr_load(modPage.screen);
}

// ---------------------------------------------------------------------------
// updateSettingsPage
// ---------------------------------------------------------------------------
void BmsLvglUi::updateSettingsPage()
{
    char buf[320];
    snprintf(buf, sizeof(buf),
        "PolyBMS\n"
        "Cells:%d  Ser:%d  Par:%d\n"
        "OV:%.2fV  UV:%.2fV\n"
        "BalV:%.2fV +/-%.3fV\n"
        "BalInh: %s\n"
        "ChgHB: 0x%03lX  %s\n"
        "Mods: %d",
        settings.numCells, settings.numSeries, settings.numParallel,
        settings.OverVSetpoint, settings.UnderVSetpoint,
        settings.balanceVoltage, settings.balanceHyst,
        bms.getBalanceInhibit() ? "ON" : "off",
        (unsigned long)settings.chargerHeartbeatID,
        settings.canInhibitEnabled ? (can.getChargerActive() ? "CHG-OK" : "TIMEOUT") : "off",
        bms.getNumModules()
    );
    lv_label_set_text(settPage.textLabel, buf);

    if (lv_scr_act() != settPage.screen)
        lv_scr_load(settPage.screen);
}

#endif // HAS_DISPLAY
