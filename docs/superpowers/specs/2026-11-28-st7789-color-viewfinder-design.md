# ST7789V 2.0" full-color viewfinder — design (approved in session, 2026-11-28)

## Intent

Replace the 1-bit SSD1306 OLED viewfinder (128x64, I2C on GPIO41/42) with a
2.0" ST7789V TFT module (240x320, 4-line SPI, full color). The viewfinder
becomes a full-color RGB565 preview; the still-capture pipeline is untouched.

## Goals / non-goals

- Goals: color viewfinder at ~20-30 fps, same status/toast UI hierarchy,
  same aspect-fit letterbox behaviour, stills unaffected.
- Non-goals: backlight PWM dimming (no spare GPIO), DMA transfers
  (upgrade only if fps disappoints), touch, keeping the OLED.

## Constraints

- Free GPIOs after removing the OLED: 1, 41, 42, 47, 48 (14 stays the filter
  button). The ST7789 needs exactly 5: SCL->42, SDA->41, CS->47, DC->48,
  RES->1; BLK ties to 3.3 V (always on, 60-80 mA).
- Internal RAM is ~72% used: the 320x240 RGB565 canvas (~150 KB) must be
  PSRAM, allocated once (no per-frame allocation rule).
- ESP32-S3 core default FSPI pins are GPIO12/11/13 = camera data lines, so
  SPI.begin(42, -1, 41, 47) must run BEFORE display.init() (Adafruit's
  initSPI() re-calls SPI.begin() with no args; a begun bus keeps its pins).
- Viewfinder decode stays JPG_SCALE_8X (160x128 RGB565) — the color data
  already exists today and is currently discarded for the 1-bit path.
- No firmware unit-test suite: `pio run` + `tools/jpeg_filter_test` are the
  automated gates; on-device sanity is explicitly deferred (module not wired).

## Approaches considered

1. Adafruit ST7735/ST7789 library (CHOSEN): shares the Adafruit_GFX base
   already in lib_deps, so every text/toast/border call keeps compiling;
   hardware SPI via the SPIClass constructor; verified against the library
   source (writePixels handles the 565 byte order; setSPISpeed is the knob).
2. TFT_eSPI / LovyanGFX: faster (DMA), but a new drawing API and config
   surface. Upgrade path only if 20-30 fps disappoints.

## Decisions

- Landscape orientation (setRotation 1): SXGA fits 300x240 with 10 px side
  bars; XGA/SVGA/VGA fit 320x240 exactly. Portrait would be an uneven 1.5x.
- TFT_SPI_FREQ macro, default 40 MHz (80 MHz if wiring tolerates it).
- Preview mode mechanism keeps its shape: PREVIEW_MODE_COLOR is the only
  supported value; anything else fails the build (#error).
- Text hierarchy scales 2x: 4x headlines (max 13 chars), 2x details.
- Known module variance: some clones need invertDisplay(true) or have R/B
  swapped — on-device knobs, documented in README troubleshooting.

## Left to the builder

Exact code placement following the approved plan:
docs/superpowers/plans/2026-11-28-st7789-color-viewfinder.md
