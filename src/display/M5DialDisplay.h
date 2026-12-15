#pragma once
// =============================================================================
// M5DialDisplay - IDisplay for the M5Stack Dial (StampS3 + GC9A01 240x240 round
// LCD + rotary encoder). First concrete display; owns the M5GFX panel flush and
// the encoder input, and drives the shared board-neutral BmsLvglUi.
//
// Hardware (per robertwa1974/M5Dial-BMS):
//   GC9A01 panel : handled by M5Unified (M5.Display)
//   Rotary enc   : GPIO40(A) 41(B) 42(BTN)  -> rotate = page nav, press = pack
// =============================================================================
#include "IDisplay.h"
#include "BmsLvglUi.h"

class M5DialDisplay : public IDisplay {
public:
    bool begin() override;
    void tick() override;
    void showStartup(const char *msg) override;
    void markDirty() override;

private:
    BmsLvglUi ui_;
    bool      initialized_  = false;
    uint32_t  lastLvglTick_ = 0;
    uint32_t  lastRefresh_  = 0;
    int       lastEncStep_  = 0;
    bool      btnPrev_      = false;
    uint32_t  btnDownMs_    = 0;
};
