#pragma once
#include <Arduino.h>
#include <Adafruit_ST7789.h>
#include "preview_types.h"

// Full-color renderer: push the prepared RGB565 frame straight to the panel.
// No byte swap needed: jpg2rgb565 produces words with R in the high bits, and
// drawRGBBitmap sends them MSB-first, which is exactly the byte order the
// ST7789 window protocol expects.
inline void colorDraw(Adafruit_ST7789& disp, const PreviewFrame& f) {
  disp.drawRGBBitmap(f.x, f.y, f.px, f.w, f.h);
}
