#pragma once
// =============================================================================
// Screenshot.h - one-shot LVGL screen capture for display-bearing boards.
//
// Re-renders the active LVGL screen into a buffer and wraps it as a 16bpp
// BMP (BI_BITFIELDS, RGB565 native). Split across two contexts:
//   - the web handler (ESPAsyncWebServer, async TCP task) only touches the
//     request/ready flags and reads the finished buffer;
//   - the actual capture runs in screenshotService(), called from the display
//     loop where LVGL access is safe.
//
// Semantics: a GET with no image pending requests one (service() captures on
// the next display tick); a GET with an image ready serves and consumes it.
// Single sequential client assumed (the buffer is freed on the next capture).
// =============================================================================
#include <stdint.h>
#include <stddef.h>

void           screenshotRequest();               // ask for a fresh capture
bool           screenshotReady();                  // a BMP is available to serve
const uint8_t *screenshotData(size_t *len);        // BMP bytes, or NULL if none
void           screenshotConsume();                // clear ready after serving
void           screenshotService();                // call from display tick (LVGL ctx)
