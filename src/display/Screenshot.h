#pragma once
// =============================================================================
// Screenshot.h - one-shot LVGL screen capture for display-bearing boards.
//
// Re-renders the active LVGL screen into a buffer and wraps it as a 16bpp
// BMP (BI_BITFIELDS, RGB565 native). Split across two contexts:
//   - the web handler (ESPAsyncWebServer, async TCP task) requests a capture
//     and, once one is ready, streams it out and frees it;
//   - the capture itself runs in screenshotService(), called from the display
//     loop where LVGL access is safe.
//
// Lifecycle (single sequential client assumed):
//   GET with nothing ready        -> screenshotRequest(); reply 503 "retry"
//   display tick                  -> screenshotService() captures into s_bmp
//   GET with a capture ready       -> screenshotBeginSend() hands back the buffer
//                                     and marks a transfer in progress; the route
//                                     streams it chunk by chunk
//   transfer ends / client drops   -> screenshotEndSend() frees the buffer
//
// The buffer is freed as soon as the transfer ends (not on the next capture),
// which matters on the PSRAM-less M5Dial where ~115 KB pinned in internal RAM
// starves the TCP/IP stack. A capture never runs while a transfer is live, so
// the buffer is never freed out from under a response that is still sending.
// =============================================================================
#include <stdint.h>
#include <stddef.h>

void           screenshotRequest();                 // ask for a fresh capture
bool           screenshotReady();                    // a BMP is available to serve
const uint8_t *screenshotBeginSend(size_t *len);     // claim the buffer for a transfer (NULL if none/busy)
void           screenshotEndSend();                  // transfer done: free the buffer
void           screenshotService();                  // call from display tick (LVGL ctx)
