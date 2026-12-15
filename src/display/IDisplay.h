#pragma once
// =============================================================================
// IDisplay - board-neutral BMS display frontend.
//
// main.cpp talks only to this interface, so the app stays display-agnostic.
// Each physical panel is a concrete IDisplay that owns its transport (panel
// flush + input device) and delegates all page/widget logic to the shared,
// board-neutral BmsLvglUi. Adding "another display type" means another
// IDisplay implementation reusing the same BmsLvglUi - not a UI rewrite.
//
// First concrete: M5DialDisplay (GC9A01 round LCD + rotary encoder).
// =============================================================================

class IDisplay {
public:
    virtual ~IDisplay() {}

    virtual bool begin()                     = 0; // bring up panel + LVGL + input
    virtual void tick()                      = 0; // service from loop() (~10 ms)
    virtual void showStartup(const char *msg) = 0; // splash text before BMS ready
    virtual void markDirty()                 = 0; // force a redraw next tick
};
