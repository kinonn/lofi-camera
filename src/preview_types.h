#pragma once
#include <Arduino.h>

// Largest preview the TFT can show. Dictates the canvas size allocated once
// in PSRAM by the caller of previewPrepare().
#define PREVIEW_MAX_W 320
#define PREVIEW_MAX_H 240

// An aspect-fit, letterboxed downsample of one camera frame, ready for a
// preview renderer. This is the only thing renderers get, so they are free of
// camera/display details and easy to swap. px is RGB565 and lives in PSRAM:
// internal RAM is ~72% used, the 320x240 canvas is ~150 KB, and per-frame
// allocation is forbidden (see AGENTS.md).
struct PreviewFrame {
  uint16_t* px;  // w * h RGB565 pixels, allocated once by the caller
  int w;         // image width in pixels
  int h;         // image height in pixels
  int x;         // left offset on the display
  int y;         // top offset on the display
};
