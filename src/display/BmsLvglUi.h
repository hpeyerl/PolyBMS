#pragma once
// =============================================================================
// BmsLvglUi - board-neutral LVGL page logic for the BMS.
//
// A concrete IDisplay brings up the panel + registers an lv_disp first, then
// owns one of these and drives it:
//   buildAll()      once, after lv_disp is registered
//   serviceDirty()  redraw the active page if dirty (call after lv_tick_inc)
//   next/prev/home  input (encoder) navigation
//
// Reads pack state from the global PackManager `bms`, config from `settings`,
// charger status from `can`, WiFi IP from `wifi`. No panel/driver code here -
// that lives in the concrete IDisplay, so this UI is reused by every display.
//
// Ported from robertwa1974/M5Dial-BMS (src/Display.cpp) and rewired onto
// PolyBMS's PackManager: iterate by live module HANDLE (getModule/getPoolCount/
// isExisting) instead of BMSModuleManager's fixed 1..N addresses.
// =============================================================================
#include <Arduino.h>

#define BMSUI_MAX_LIVE   64   // iteration cap for live module handles

class BmsLvglUi {
public:
    void buildAll();                  // create screens (lv_disp must be registered)
    void serviceDirty();              // redraw active page if marked dirty
    void markDirty()  { dirty_ = true; }
    void showStartup(const char *msg);

    void nextPage();                  // encoder rotate +
    void prevPage();                  // encoder rotate -
    void homePage();                  // encoder press -> pack page

private:
    int  currentPage_ = 0;            // 0=pack, 1..numLive=module, numLive+1=settings
    bool dirty_       = true;

    int  liveHandles_[BMSUI_MAX_LIVE];
    int  numLive_     = 0;

    void refreshLiveHandles();
    int  pageCount() const { return numLive_ + 2; }  // pack + modules + settings

    void buildPackPage();
    void buildModulePage();
    void buildSettingsPage();
    void updatePackPage();
    void updateModulePage(int handle);
    void updateSettingsPage();
};
