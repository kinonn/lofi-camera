#pragma once
#include <math.h>
#include <Arduino.h>
#include <Adafruit_ST7789.h>
#include "preview_types.h"

// ---------------------------------------------------------------------------
// TFT viewfinder image processing, selected at compile time.
//
// Select the supported renderer by setting PREVIEW_MODE in platformio.ini.
// Full-color RGB565 is the only firmware renderer; unsupported selections
// fail below.
//
// This only affects what is drawn on the TFT. Saving full-resolution JPEGs
// to the SD card goes through a completely separate path and is unaffected.
// ---------------------------------------------------------------------------
#define PREVIEW_MODE_COLOR 1

#ifndef PREVIEW_MODE
#define PREVIEW_MODE PREVIEW_MODE_COLOR
#endif

#if PREVIEW_MODE != PREVIEW_MODE_COLOR
#error "PREVIEW_MODE must be PREVIEW_MODE_COLOR"
#endif

#include "preview_color.h"

// Preview tone. The 1/8 viewfinder decode is a block average: its histogram
// sits compressed around mid-grey, which reads as washed out on the panel.
// The old 1-bit pipeline compensated with DITHER_CONTRAST for the same
// reason; this is the colour equivalent. A mild S-curve (no clipping) is
// applied to the RGB565 data right after decode, so saved JPEGs are never
// touched. Percent scale: 100 = off, 130 = default (mid-grey slope ~1.3,
// matching the old dither strength). Monotonic up to 150.
#ifndef PREVIEW_CONTRAST
#define PREVIEW_CONTRAST 130
#endif
#if PREVIEW_CONTRAST < 100 || PREVIEW_CONTRAST > 150
#error "PREVIEW_CONTRAST must be 100..150 (percent)"
#endif

static uint8_t previewToneR[32];
static uint8_t previewToneG[64];
static uint8_t previewToneB[32];
static bool previewToneReady = false;

// One S-curve point: y = t + k*t*(1-t)*(2t-1), mapped back to `maxV` levels.
// k = (PREVIEW_CONTRAST - 100)/50 caps at 1, where the curve stays monotonic.
static inline float previewTonePoint(float t) {
  const float k = (PREVIEW_CONTRAST - 100) / 50.0f;
  return t + k * t * (1.0f - t) * (2.0f * t - 1.0f);
}

// Build the per-channel lookup tables once at boot (128 entries total).
static inline void previewToneInit(void) {
  if (previewToneReady) return;
  for (int i = 0; i < 32; i++) {
    const uint8_t v = (uint8_t)lroundf(previewTonePoint(i / 31.0f) * 31.0f);
    previewToneR[i] = v;
    previewToneB[i] = v;
  }
  for (int i = 0; i < 64; i++) {
    previewToneG[i] = (uint8_t)lroundf(previewTonePoint(i / 63.0f) * 63.0f);
  }
  previewToneReady = true;
}

// Remap a decoded RGB565 buffer in place. Three masked lookups per pixel.
static inline void previewToneApply(uint16_t* px, int count) {
  if (PREVIEW_CONTRAST == 100) return;
  for (int i = 0; i < count; i++) {
    const uint16_t v = px[i];
    px[i] = (uint16_t)((previewToneR[(v >> 11) & 0x1F] << 11) |
                       (previewToneG[(v >> 5) & 0x3F] << 5) |
                       previewToneB[v & 0x1F]);
  }
}

// Downscale `img` to fit the display while preserving aspect ratio, centring
// the result (letterbox). Nearest-neighbour is deliberate: the source is
// already close to the target size after the sensor's own binning, and it
// keeps per-frame cost predictable.
inline void previewPrepare(PreviewFrame& f, const uint16_t* img,
                           int srcW, int srcH, int screenW, int screenH) {
  if (srcW <= 0 || srcH <= 0 || !img) {
    f.w = 0;
    f.h = 0;
    f.x = 0;
    f.y = 0;
    return;
  }

  const float scale = fminf((float)screenW / (float)srcW,
                            (float)screenH / (float)srcH);
  int dw = (int)(srcW * scale);
  int dh = (int)(srcH * scale);
  if (dw < 1) dw = 1;
  if (dh < 1) dh = 1;
  if (dw > PREVIEW_MAX_W) dw = PREVIEW_MAX_W;
  if (dh > PREVIEW_MAX_H) dh = PREVIEW_MAX_H;

  f.w = dw;
  f.h = dh;
  f.x = (screenW - dw) / 2;
  f.y = (screenH - dh) / 2;

  for (int y = 0; y < dh; y++) {
    const uint16_t* row = img + (y * srcH / dh) * srcW;
    uint16_t* dst = f.px + y * dw;
    for (int x = 0; x < dw; x++) {
      dst[x] = row[x * srcW / dw];
    }
  }
}

// Render a prepared frame using the selected mode. Clearing the panel and
// owning the window writes stays with the caller, so renderers only draw.
inline void previewDraw(Adafruit_ST7789& disp, const PreviewFrame& f) {
  colorDraw(disp, f);
}
