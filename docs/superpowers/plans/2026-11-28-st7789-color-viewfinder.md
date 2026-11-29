# ST7789V 2.0" full-color viewfinder Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the 1-bit OLED viewfinder with a full-color ST7789V 240x320 SPI panel fed by the existing RGB565 decode.

**Architecture:** Keep the preview/capture separation and the PREVIEW_MODE mechanism shape; swap the display object, turn the discarded RGB565 data into the rendered frame, and push it as one bitmap per frame. All firmware display code stays header-only.

**Tech Stack:** PlatformIO + Arduino (ESP32-S3), Adafruit_GFX + Adafruit ST7735/ST7789.

**Spec:** `docs/superpowers/specs/2026-11-28-st7789-color-viewfinder-design.md`

## Global Constraints

- No firmware unit-test suite: the automated gate is `pio run` (green build, RAM ~72% / flash ~16% expected) plus `tools/jpeg_filter_test/run_filter_test.py`. On-device sanity is deferred and must be called out explicitly at the end.
- Header-only modules; no new `.cpp`.
- Every tunable is an `#ifndef MACRO` / `#define MACRO default` pair; invalid compile-time selections fail with `#error`.
- No per-frame or per-shot heap allocation; PSRAM canvas allocated once.
- `DBG()` logging, fixed `snprintf` buffers, no `String`.
- Do not touch: camera stream/fallback ladder, still pipeline (looks, border, EXIF, `JpegWriteFn`), SD logic, dual-core worker, camera pin map.
- Camera pins 4-18, SD 38/39/40, USB 19/20, strapping 0/45/46 stay unassigned to the TFT.

## Review Focus

1. `SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS)` must execute BEFORE `display.init()` — otherwise the S3 core's default FSPI pins (GPIO12/11/13) are camera data lines. Pin: code order in setup() (Task 2 step 6, comment in code).
2. `PreviewFrame.px` must be non-null before `previewPrepare()` — the one-time PSRAM alloc guard in `drawPreview()` (Task 2 step 6). Build cannot catch a null deref.
3. Headline strings must fit the 4x font (max 13 chars: "CAM FAILED", "NO SD CARD" fit); detail lines 2x (26 chars). Pin: comments in `centeredText`/`showText` updated with the new caps (Task 2 step 6).
4. ST7789 clone color variance (needs `invertDisplay(true)` or MADCTL BGR) — knob comments in setup() + README troubleshooting line (Task 3). On-device only.
5. Backlight current 60-80 mA on the 3.3 V rail — README hardware note (Task 3).

---

### Task 1: Build config — swap display library and select the color mode

**Files:**
- Modify: `platformio.ini` (lines 11-13 comment, line 36 `-DPREVIEW_MODE`, lines 37-39 `lib_deps`)

**Interfaces:**
- Produces: `-DPREVIEW_MODE=PREVIEW_MODE_COLOR` build flag; lib_deps contains `adafruit/Adafruit ST7735 and ST7789 Library` and no `Adafruit SSD1306`.

- [ ] **Step 1: Edit `platformio.ini`**

Replace the SSD1306 comment lines and lib entry with the ST7789 equivalents; change the flag to `PREVIEW_MODE_COLOR`. Keep every other build flag byte-identical.

- [ ] **Step 2: Verify the expected red**

Run: `pio run`
Expected: FAIL — `preview.h` still guards `#if PREVIEW_MODE != PREVIEW_MODE_FLOYD_STEINBERG` with `#error`. That confirms the selection mechanism is live.

- [ ] **Step 3: Commit**

```bash
git add platformio.ini
git commit -m "build: swap SSD1306 for ST7789 lib, select PREVIEW_MODE_COLOR"
```

---

### Task 2: Firmware — full-color preview pipeline on the ST7789

**Files:**
- Modify: `src/preview_types.h` (whole file, 18 lines)
- Create: `src/preview_color.h`
- Modify: `src/preview.h` (guards, prepare, dispatch)
- Delete: `src/preview_floyd_steinberg.h`
- Modify: `src/main.cpp` (includes, pin-map comment block, TFT macros, globals, `centeredText`/`showText`/`showFilterToast`, `decodePreviewGray` -> `decodePreviewColor`, `drawPreview`, `streamFrame` DBG text, `setup()` display init)

**Interfaces:**
- Consumes: `jpg2rgb565(fb->buf, fb->len, previewRgb, JPG_SCALE_8X)` (unchanged esp32-camera helper).
- Produces:
  - `#define TFT_SCK 42 / TFT_MOSI 41 / TFT_CS 47 / TFT_DC 48 / TFT_RST 1` and `#ifndef TFT_SPI_FREQ` default `40000000L` (main.cpp).
  - `SCREEN_WIDTH 320`, `SCREEN_HEIGHT 240`.
  - `struct PreviewFrame { uint16_t* px; int w, h, x, y; }` with `PREVIEW_MAX_W 320`, `PREVIEW_MAX_H 240`.
  - `inline void previewPrepare(PreviewFrame& f, const uint16_t* img, int srcW, int srcH, int screenW, int screenH)` — same aspect-fit letterbox math, RGB565 pixels.
  - `inline void previewDraw(Adafruit_ST7789& disp, const PreviewFrame& f)` — dispatches to `colorDraw()`.
  - `inline void colorDraw(Adafruit_ST7789& disp, const PreviewFrame& f)` — `disp.drawRGBBitmap(f.x, f.y, f.px, f.w, f.h)`.
  - `static bool decodePreviewColor(const camera_fb_t* fb)` — fills `previewRgb` (PSRAM, once-allocated) and `previewSrcW/previewSrcH`.
  - `void drawPreview(const uint16_t* img, int w, int h)`.

- [ ] **Step 1: Rewrite `src/preview_types.h`**

`PREVIEW_MAX_W 320`, `PREVIEW_MAX_H 240`; `PreviewFrame.px` becomes `uint16_t*` (RGB565, PSRAM-backed, allocated once by the caller) with a comment saying why (internal RAM is ~72% used; no per-frame allocation).

- [ ] **Step 2: Create `src/preview_color.h`**

Header-only renderer exposing `colorDraw(Adafruit_ST7789&, const PreviewFrame&)` as one `drawRGBBitmap` call, with the byte-order comment (jpg2rgb565 words and drawRGBBitmap both put R in the high byte on the wire — no swap needed).

- [ ] **Step 3: Edit `src/preview.h`**

`#define PREVIEW_MODE_COLOR 1`; `#ifndef PREVIEW_MODE` defaults to it; `#if PREVIEW_MODE != PREVIEW_MODE_COLOR` -> `#error`; include `preview_color.h`; `previewPrepare` takes `const uint16_t* img` (loop body unchanged, pixel type generic); `previewDraw(Adafruit_ST7789&, ...)` dispatches to `colorDraw`. Update the header comment block (OLED -> TFT wording).

- [ ] **Step 4: Delete `src/preview_floyd_steinberg.h`** (`git rm`)

- [ ] **Step 5: Edit `src/main.cpp`**

Order matters, do all of:
1. Includes: drop `Wire.h`, `Adafruit_SSD1306.h`; add `SPI.h`, `Adafruit_ST7789.h`.
2. Rewrite the verified-pin-map comment block (lines ~19-42): TFT wiring SCL->IO42, SDA->IO41, CS->IO47, DC->IO48, RES->IO1, BLK->3V3; free-pin line updates; keep every DO-NOT-USE line.
3. Macros: replace `OLED_SDA/OLED_SCL/OLED_ADDR` with `TFT_SCK/TFT_MOSI/TFT_CS/TFT_DC/TFT_RST` and `#ifndef TFT_SPI_FREQ 40000000L`; `SCREEN_WIDTH 320`, `SCREEN_HEIGHT 240`.
4. Globals: `Adafruit_ST7789 display(&SPI, TFT_CS, TFT_DC, TFT_RST);`; rename `oledReady` -> `tftReady` (all uses).
5. `centeredText`: same math, `setTextSize`/`print` unchanged, comment updated (4x = 13 chars, 2x = 26 chars).
6. `showText` / `showFilterToast`: `clearDisplay()` -> `fillScreen(ST77XX_BLACK)`; `SSD1306_WHITE` -> `ST77XX_WHITE`; sizes x2 (headline 2->4, details 1->2; toast name 2->4, caption 1->2); pixel arithmetic (16/22/14, 16/6/8) doubled (32/44/28, 32/12/16); `display.display()` calls removed (ST7789 is immediate-mode); border `drawRect` unchanged.
7. Decode: `decodePreviewColor` keeps the jpg2rgb565 call and the RGB565 bit-layout comment (now explaining the panel byte-order compatibility), drops the Rec.709 luma loop and `previewGray*` buffers; sets `previewSrcW/H`.
8. `drawPreview`: signature `(const uint16_t* img, int w, int h)`; one-time `ps_malloc` of `frame.px` (PREVIEW_MAX_W*PREVIEW_MAX_H*2, bail on failure); `previewPrepare` + `previewDraw`; border rect + look glyph scaled (4x cell 24x32 at `(SCREEN_WIDTH-28, 4)`, black fill keeps the letter readable); no `display()` push.
9. `streamFrame`: `drawPreview(previewRgb, previewSrcW, previewSrcH)`; fps DBG string "TFT viewfinder".
10. `setup()`: remove `Wire.begin`; then, in this exact order with the camera-pins comment: `SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);` -> `display.init(240, 320);` -> `display.setRotation(1);` -> `display.setSPISpeed(TFT_SPI_FREQ);` -> `display.fillScreen(ST77XX_BLACK);` -> `tftReady = true;`. Add the clone-variance knob comments (`invertDisplay(true)`, MADCTL BGR) here. Delete the SSD1306 probe/retry block; update stale "OLED" comments elsewhere (bisect switch comment ~line 434, RAM comment ~line 320).

- [ ] **Step 6: Verify green**

Run: `pio run`
Expected: PASS, RAM ~72%, flash ~16% (±2%: SSD1306 out, ST7789 in).

- [ ] **Step 7: Commit**

```bash
git add -A src
git commit -m "feat: full-color ST7789 viewfinder replaces 1-bit OLED"
```

---

### Task 3: Docs — README and AGENTS.md match the new hardware

**Files:**
- Modify: `README.md` (OLED sections: hardware/wiring, preview behaviour, fps notes, troubleshooting line for clone color variance and backlight current)
- Modify: `AGENTS.md` (GPIO41/42 line -> TFT SPI pins note; extension point signature `Adafruit_SSD1306&` -> `Adafruit_ST7789&`; "PREVIEW_MODE only affects the OLED" -> TFT; "grayscale" renderer description -> RGB565)

**Interfaces:**
- Consumes: the TFT pin map and macros from Task 2.
- Produces: documentation consistent with the code (README is the source of truth).

- [ ] **Step 1: Update README.md** — grep `OLED|SSD1306|preview`, rewrite each hit to the ST7789 reality (wiring table, colour preview, expected fps, troubleshooting knobs).
- [ ] **Step 2: Update AGENTS.md** — the four spots listed in Files.
- [ ] **Step 3: Verify docs consistency** — `grep -in "oled|ssd1306" README.md AGENTS.md src` returns only historical/changelog-free hits (expected: none in src, none describing current behaviour in the docs).
- [ ] **Step 4: Commit**

```bash
git add README.md AGENTS.md
git commit -m "docs: ST7789 full-color viewfinder replaces OLED"
```

---

### Task 4: Verification

**Files:** none (verification only)

- [ ] **Step 1: Full automated gate** — `pio run` green; `tools/jpeg_filter_test/run_filter_test.py` green.
- [ ] **Step 2: Diff review** — `git diff main...HEAD -- src` — confirm no camera pin, SD, EXIF, or dual-core code touched; confirm no per-frame allocation; confirm TFT macros are `#ifndef` pairs.
- [ ] **Step 3: State what was NOT verified on hardware** — viewfinder color/fps/clone-variance knobs, physical fit of the 2.0" module, and the boot behaviour with the panel wired (SPI writes to nothing are harmless, but this session cannot flash the board).
