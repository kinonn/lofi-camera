#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "SD_MMC.h"
#include "FS.h"
#include "preview.h"
#include "jpeg_filter.h"
#include "exif.h"
#include "img_converters.h"
#include "esp32-hal-psram.h"
#include "esp_system.h"

// ---------- User config ----------
// Verified pin map (ESP32-S3-CAM, ESP32-S3R8, 8 MB octal PSRAM):
//   Camera (fixed, do not reuse): D0-D7 = 11,9,8,10,12,18,17,16;
//     XCLK=15, PCLK=13, VSYNC=6, HREF=7, SCCB SDA=4, SCL=5 (the driver uses
//     I2C port 1). Neither PWDN nor sensor reset
//     is wired (CAM_RST only has a pull-up), so both stay -1.
//   SD_MMC 1-bit (fixed): CLK=39, CMD=38, DATA0=40; D1-D3 are unconnected.
//   DO NOT USE: GPIO0 (BOOT strapping -- it is the shutter here),
//     GPIO2 (onboard yellow-green LED via 1k), GPIO3 (flash LEDs, active
//     HIGH), GPIO4-13/15-18 (camera), GPIO19/20 (USB D-/D+),
//     GPIO26-37 (in-package flash + octal PSRAM), GPIO38/39/40 (SD),
//     GPIO43/44 (UART0), GPIO45/46 (strapping; 45 is not on the header).
//   Header pins: GPIO14 is the filter button. The ST7789 takes the pins the
//   OLED freed plus 1: 41, 42, 47, 48 and 1. 41/42 are the JTAG MTDI/MTMS
//   pins, so external JTAG is unavailable (USB-Serial-JTAG still works).
//   Wiring (2.0" ST7789V SPI module, silkscreen labels on the header):
//   TFT SCL -> IO42, TFT SDA -> IO41, CS -> IO47, DC -> IO48, RES -> IO1,
//     VDD -> 3V3, GND -> GND. The 7-pin breakout hardwires the LEDA/LEDK
//     backlight on its PCB -- there is no BLK pin and nothing to connect.
//   Button: the onboard BOOT button (GPIO0, 10k pull-up) is the shutter.
//     GPIO0 is sampled only at reset; pressing it at runtime is just a GPIO
//     read. Holding it through a reset enters ROM download mode.
//   Filter button: GPIO14 -> GND, internal pull-up. Short press cycles the
//     look; long press toggles the preserving white border. GPIO14 is not a
//     strapping pin, so a held button cannot affect boot.
//   SD card: FAT32 microSD in the onboard slot.
// SPI pins for the ST7789. Any free GPIO works on the S3 (GPIO matrix), so
// these are the five pins the removed OLED left behind plus GPIO1.
#define TFT_SCK 42
#define TFT_MOSI 41
#define TFT_CS 47
#define TFT_DC 48
#define TFT_RST 1
// 40 MHz is safe on jumper wires; 80 MHz often works on short direct wiring
// and roughly halves the per-frame push.
#ifndef TFT_SPI_FREQ
#define TFT_SPI_FREQ 40000000L
#endif
#define BUTTON_PIN 0
#ifndef FILTER_BUTTON_PIN
#define FILTER_BUTTON_PIN 14
#endif
#ifndef FILTER_LONG_PRESS_MS
#define FILTER_LONG_PRESS_MS 700
#endif
#ifndef FILTER_DEBOUNCE_MS
#define FILTER_DEBOUNCE_MS 30
#endif
#ifndef FILTER_TOAST_MS
#define FILTER_TOAST_MS 2000
#endif
#define SCREEN_WIDTH 320
#define SCREEN_HEIGHT 240

// Drawn preview size, independent of the camera stream. The stream stays SXGA
// (stills share it), so a smaller drawn image cuts only the costs we own: the
// nearest-neighbour scale loop and the SPI push. 2/3 of the full 300x240 fit;
// the uncovered border stays black from the initial fillScreen (nothing is
// cleared per frame). Raise back toward 320x240 if fps turns out not to be
// the binding constraint.
#ifndef PREVIEW_DRAW_W
#define PREVIEW_DRAW_W 200
#endif
#ifndef PREVIEW_DRAW_H
#define PREVIEW_DRAW_H 160
#endif
#if PREVIEW_DRAW_W < 32 || PREVIEW_DRAW_W > PREVIEW_MAX_W || \
    PREVIEW_DRAW_H < 32 || PREVIEW_DRAW_H > PREVIEW_MAX_H
#error "PREVIEW_DRAW_W/H must fit inside the PreviewFrame canvas (320x240)"
#endif

// Debug logging goes to the native USB-C CDC port (ARDUINO_USB_CDC_ON_BOOT),
// so it shares a pin with nothing and no longer has to be compiled out.
#define DBG_ENABLED 1
#define DBG(...) do { if (DBG_ENABLED) Serial.printf(__VA_ARGS__); } while (0)

// Auto-exposure target bias: -2 (darker) .. +2 (brighter), 0 = neutral.
// Shared by the preview and the stills (one sensor), so changes affect the
// saved JPEGs too; lower it if highlights blow out.
#define AE_LEVEL 0

// Still JPEG quality, esp32-camera scale 0-63 (lower = better and larger).
// 6 keeps the sensor's 8x8 blocks out of smooth sky; 10 left visible tiles.
// The re-encode quality is a separate macro, JPEG_REENCODE_QUALITY, living in
// jpeg_filter.h -- the encoder (fmt2jpg/jpge) uses the opposite scale.
#ifndef JPEG_QUALITY
#define JPEG_QUALITY 6
#endif

// Camera orientation. The module is mounted upside down in its housing, so the
// vertical flip corrects the sensor; CAM_HMIRROR must stay 0 or both the TFT
// preview and the saved JPEGs come out left-right reversed. Set both to 0 for
// a normally oriented module. Both are applied at the sensor, so preview and
// stills stay consistent.
#ifndef CAM_VFLIP
#define CAM_VFLIP 1
#endif
#ifndef CAM_HMIRROR
#define CAM_HMIRROR 0
#endif

// Viewfinder recovery. A few dropped frames are normal (mode switches, SD
// activity, a slow AGC step), so a restart only happens once the camera has
// produced nothing for CAM_STALL_MS. Failed restarts back off so the unit
// cannot thrash -- an unthrottled retry loop flickers between two TFT
// messages and hammers the sensor with init cycles.
#define CAM_STALL_MS 1500
#define CAM_BACKOFF_MIN_MS 1000
#define CAM_BACKOFF_MAX_MS 8000

// ESP32-S3-CAM camera connector (same signals as the ESP32-S3-EYE header;
// the board's own CameraWebServer example selects CAMERA_MODEL_ESP32S3_EYE).
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

// ---------- Globals ----------
Adafruit_ST7789 display(&SPI, TFT_CS, TFT_DC, TFT_RST);

unsigned long frames = 0;
unsigned long lastFpsT = 0;
bool sdReady = false;
bool tftReady = false;
// Status screens (showText / showFilterToast) write straight to the panel and
// the ST7789 has no framebuffer: the preview only redraws its 200x160 box, so
// status text that reached the black surround would linger. This flag forces
// one full blank on the next streamed frame. Starts true so boot text cannot
// survive into the first preview frame.
bool panelNeedsClear = true;
bool btnPrev = true;  // pull-up idle HIGH

// Runtime filter selection lives in NVS so the last look/border survives a
// reboot. The defaults match the checked-in build (T-Max, no border).
#define PREFS_NAMESPACE "lofi"
#define PREFS_KEY_LOOK "look"
#define PREFS_KEY_BORDER "border"
static Preferences prefs;
static bool prefsReady = false;

// Filter button edge capture. The main loop blocks on camera frames (~5 fps),
// so polling GPIO14 there would miss a normal tap; the ISR records the press
// duration and the loop drains the resulting counters. Counters (not a single
// event slot) keep presses that arrive during a capture or an SD wait.
static volatile bool filterBtnLevel = true;
static volatile bool filterBtnPressed = false;
static volatile uint32_t filterBtnEdgeMs = 0;
static volatile uint32_t filterBtnPressMs = 0;
static volatile uint8_t filterBtnShortCount = 0;
static volatile uint8_t filterBtnLongCount = 0;
static unsigned long filterToastUntil = 0;

static unsigned int lastPhotoIdx = 0;
unsigned long lastBtnT = 0;
int sdFailStreak = 0;
unsigned long lastSdCheck = 0;
unsigned long lastFrameT = 0;  // time of the last good viewfinder frame

// One horizontally centred line in the default 5x7 font at `size`. The cell
// advances 6 px per size step: a 4x headline tops out at 13 characters on the
// 320 px panel, a 2x line at 26.
static void centeredText(const char* s, int y, uint8_t size) {
  display.setTextSize(size);
  display.setCursor((SCREEN_WIDTH - (int)strlen(s) * 6 * size) / 2, y);
  display.print(s);
}

// Status screen: one 4x headline and up to two 2x details, centred as a block.
// The 4x font is 28 px tall and advances 24 px, so headlines must stay at 13
// characters or less; details stay 2x because they carry filenames and
// counters. The filter toast below uses the same hierarchy.
void showText(const char* l1, const char* l2 = nullptr, const char* l3 = nullptr) {
  DBG("[TFT] %s %s %s\n", l1, l2 ? l2 : "", l3 ? l3 : "");
  if (!tftReady) return;
  panelNeedsClear = true;
  display.fillScreen(ST77XX_BLACK);
  display.setTextColor(ST77XX_WHITE);

  // 32 px headline, then a 12 px gap and 16 px per detail line.
  const int lines = 1 + (l2 ? 1 : 0) + (l3 ? 1 : 0);
  int y = (SCREEN_HEIGHT - (32 + (lines - 1) * 28)) / 2;
  centeredText(l1, y, 4);
  if (l2) {
    y += 44;
    centeredText(l2, y, 2);
  }
  if (l3) {
    y += 28;
    centeredText(l3, y, 2);
  }
}

// Filter toast. The look name is the thing being chosen, so it gets the 4x
// font (28 px tall, 13 characters per line) and the border state is a 2x
// caption underneath. Split the two-word names at their space
// (Kodachrome/64, Superia/400, T-Max/400) rather than letting the printer
// wrap mid-word. Status screens use the same 4x headline + 2x detail
// hierarchy through showText().
static void showFilterToast(const char* name, bool borderOn) {
  DBG("[TFT] %s Border %s\n", name, borderOn ? "on" : "off");
  if (!tftReady) return;
  panelNeedsClear = true;
  display.fillScreen(ST77XX_BLACK);
  display.setTextColor(ST77XX_WHITE);

  char line1[16];
  char line2[16] = "";
  const char* space = strchr(name, ' ');
  if (space) {
    snprintf(line1, sizeof(line1), "%.*s", (int)(space - name), name);
    snprintf(line2, sizeof(line2), "%s", space + 1);
  } else {
    snprintf(line1, sizeof(line1), "%s", name);
  }

  const int nameLines = line2[0] ? 2 : 1;
  const int nameH = nameLines * 32;
  const int top = (SCREEN_HEIGHT - (nameH + 12 + 16)) / 2;  // name, gap, caption

  centeredText(line1, top, 4);
  if (nameLines == 2) centeredText(line2, top + 32, 4);
  centeredText(borderOn ? "Border ON" : "Border OFF", top + nameH + 12, 2);
  // Trace the panel edge when the saved JPEG will get the preserving border:
  // one drawRect call previews the state faster than the caption alone.
  if (borderOn) display.drawRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, ST77XX_WHITE);
}

// Load the persisted look/border once, then save only when the button changes
// them. NVS is independent of the SD card, so a missing card cannot lose the
// selection.
static void loadFilterSelection(void) {
  prefsReady = prefs.begin(PREFS_NAMESPACE, false);
  if (!prefsReady) {
    DBG("NVS unavailable -- filter defaults stay active\n");
    return;
  }
  uint8_t look = prefs.getUChar(PREFS_KEY_LOOK, (uint8_t)FILTER_DEFAULT_LOOK);
  // Superia is retired from the button cycle; do not restore a stale selection.
  if (look >= FILTER_LOOK_COUNT || look == FILTER_LOOK_SUPERIA)
    look = FILTER_DEFAULT_LOOK;
  jpegFilterSetLook((FilterLook)look);
  jpegFilterSetBorder(prefs.getBool(PREFS_KEY_BORDER, FILTER_DEFAULT_BORDER));
  DBG("Filter restored: %s, border %s\n", jpegFilterLookName(jpegFilterGetLook()),
      jpegFilterGetBorder() ? "on" : "off");
}

static void saveFilterSelection(void) {
  if (!prefsReady) return;
  prefs.putUChar(PREFS_KEY_LOOK, (uint8_t)jpegFilterGetLook());
  prefs.putBool(PREFS_KEY_BORDER, jpegFilterGetBorder());
}

static void applyFilterEvents(uint8_t shortCount, uint8_t longCount) {
  if (!shortCount && !longCount) return;

  const uint8_t steps = (uint8_t)(shortCount % FILTER_CYCLE_COUNT);
  for (uint8_t i = 0; i < steps; i++) jpegFilterNextLook();
  if (longCount & 1u) jpegFilterToggleBorder();
  saveFilterSelection();

  showFilterToast(jpegFilterLookName(jpegFilterGetLook()),
                  jpegFilterGetBorder());
  // Do not block here: the shutter and SD probe must keep running. The loop
  // suppresses preview frames until this deadline so the toast stays visible.
  filterToastUntil = millis() + FILTER_TOAST_MS;
}

// GPIO14 is active-low with the internal pull-up. Capture both edges and
// classify the press on release: a long hold toggles the border, a tap moves
// to the next look. gpio_get_level/esp_timer_get_time are ISR-safe in this
// build. Presses are counted so a capture or SD wait cannot drop them.
static void IRAM_ATTR filterButtonIsr(void) {
  const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
  const bool level = gpio_get_level((gpio_num_t)FILTER_BUTTON_PIN) != 0;

  if (now - filterBtnEdgeMs < FILTER_DEBOUNCE_MS) {
    // Still latch the raw level: a release inside the debounce window must not
    // leave the state machine stuck "pressed" for the next real press.
    filterBtnLevel = level;
    return;
  }
  filterBtnEdgeMs = now;

  if (!level && filterBtnLevel) {
    filterBtnPressMs = now;
    filterBtnPressed = true;
  } else if (level && !filterBtnLevel) {
    if (filterBtnPressed) {
      if (now - filterBtnPressMs >= FILTER_LONG_PRESS_MS) {
        if (filterBtnLongCount != 255) filterBtnLongCount++;
      } else {
        if (filterBtnShortCount != 255) filterBtnShortCount++;
      }
      filterBtnPressed = false;
    }
  }
  filterBtnLevel = level;
}

// Short name for why the chip last restarted. A repeated panic and a brownout
// look identical from the outside -- both simply reset -- so this is the only
// way to tell them apart without a serial console.
static const char* resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "int-wdt";
    case ESP_RST_TASK_WDT:  return "task-wdt";
    case ESP_RST_SW:        return "sw-restart";
    case ESP_RST_EXT:       return "ext-reset";
    case ESP_RST_DEEPSLEEP: return "deep-sleep";
    default:                return "unknown";
  }
}

// The camera runs ONE continuous stream that serves both the viewfinder and
// the stills: SXGA JPEG. Because preview and capture share the configuration,
// a capture needs no deinit/init cycle and no AWB/AEC settle -- the next frame
// is simply written to the card. That removes ~1.1 s of latency per shot.
// The trade-off is that the viewfinder must decode each frame (below).
#define CAM_FRAMESIZE FRAMESIZE_SXGA
// Two frame buffers let the camera fill the next frame while the viewfinder
// decodes and draws the current one; with one buffer the loop loses a whole
// sensor frame per iteration. The old ESP32-CAM used one to halve PSRAM use
// while chasing its crash; the S3 has 8 MB and plenty of headroom.
#define CAM_FB_COUNT 2

// Fallback ladder. A large JPEG frame needs two PSRAM buffers and not every
// module -- or supply -- copes with the biggest one. Each entry is tried in
// turn and the TFT reports which one stuck, so the usable ceiling is visible
// on-device.
struct CamMode {
  framesize_t size;
  int fbCount;
};

static const CamMode CAM_MODES[] = {
  { CAM_FRAMESIZE, CAM_FB_COUNT },
  { FRAMESIZE_XGA, 2 },
  { FRAMESIZE_SVGA, 2 },
  { FRAMESIZE_VGA, 1 },
};

// Label for the TFT, derived from the mode itself so changing CAM_FRAMESIZE
// cannot leave a stale name behind.
static const char* framesizeName(framesize_t s) {
  switch (s) {
    case FRAMESIZE_SXGA: return "SXGA";
    case FRAMESIZE_XGA:  return "XGA";
    case FRAMESIZE_SVGA: return "SVGA";
    case FRAMESIZE_VGA:  return "VGA";
    default:             return "??";
  }
}

static bool cameraBegin(framesize_t size, int fbCount) {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.frame_size = size;
  config.jpeg_quality = JPEG_QUALITY;
  config.fb_count = fbCount;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    DBG("Camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    // Auto exposure / gain / white balance, set explicitly. These match the
    // OV2640 driver defaults, but stating them keeps the intent obvious and
    // guards against driver default changes.
    s->set_exposure_ctrl(s, 1);  // auto exposure (AEC)
    s->set_aec2(s, 1);           // DSP auto exposure
    s->set_gain_ctrl(s, 1);      // auto gain (AGC)
    s->set_whitebal(s, 1);       // auto white balance (AWB)
    s->set_awb_gain(s, 1);       // AWB gain
    s->set_ae_level(s, AE_LEVEL);

    // Colour-processing blocks. All of these are on by default; restating
    // them makes the expected pipeline explicit.
    s->set_special_effect(s, 0);  // 0 = no special effect
    s->set_bpc(s, 1);             // black pixel correction
    s->set_wpc(s, 1);             // white pixel correction
    s->set_lenc(s, 1);            // lens shading correction

    // Orientation, applied at the sensor so the TFT preview and the saved
    // JPEGs agree. A 180 degree rotation needs both flips.
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);

    // Neutral tone: this single stream feeds both the preview and the
    // saved JPEG, so per-mode contrast is no longer possible. The panel's
    // contrast is applied in the preview renderer instead.
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 1);
  }
  return true;
}

// Try each mode in turn. The driver is always torn down first: calling
// esp_camera_init() again on a half-initialised driver is what turned a failed
// start into a reboot loop.
static bool cameraStart(const char** chosenName) {
  for (const CamMode& m : CAM_MODES) {
    esp_camera_deinit();
    if (cameraBegin(m.size, m.fbCount)) {
      if (chosenName) *chosenName = framesizeName(m.size);
      return true;
    }
    DBG("Camera mode %s failed\n", framesizeName(m.size));
  }
  return false;
}

// Bisect switch. Set to 0 to skip the viewfinder decode entirely (the TFT
// then shows only status text, no image). If the board stops resetting, the
// JPEG decoder is implicated; if it still resets, the fault is power or the
// camera stream itself.
#ifndef PREVIEW_DECODE_ENABLED
#define PREVIEW_DECODE_ENABLED 1
#endif

// --- Viewfinder decode -----------------------------------------------------
// SXGA JPEG -> RGB565 at a fixed scale, using the library's jpg2rgb565()
// helper -- the path the official examples use -- instead of a hand-rolled
// esp_jpg_decode() callback pair. The decoder's RGB565 word keeps R in the
// high 5 bits, G in the middle 6 and B in the low 5; drawRGBBitmap sends the
// words MSB-first, so R lands in the ST7789's high byte -- the conventions
// match and the buffer reaches the panel unswapped.
//
// Scale matters for perceived contrast: at 1/8 the decoder (tjpgd) emits ONE
// sample per 8x8 block -- the DC block average -- so local contrast is
// averaged away. 1/4 keeps 2x2 samples per block and visibly restores detail,
// but measured on the S3 it drops the viewfinder to an unusable frame rate
// (the whole loop is ~5 fps at SXGA), so the default stays at 1/8 and the
// flatness is compensated by PREVIEW_CONTRAST in preview.h instead.
// Picked with a macro because JPG_SCALE_* are enum values, not #defines.
#ifndef PREVIEW_DECODE_DIV
#define PREVIEW_DECODE_DIV 8
#endif
#if PREVIEW_DECODE_DIV == 8
#define PREVIEW_JPG_SCALE JPG_SCALE_8X
#elif PREVIEW_DECODE_DIV == 4
#define PREVIEW_JPG_SCALE JPG_SCALE_4X
#else
#error "PREVIEW_DECODE_DIV must be 4 or 8"
#endif

// Scratch size for the largest runtime mode (SXGA 1280x1024); the camera
// ladder can drop to smaller modes, which decode into the same buffer.
#define PREVIEW_DECODE_W (1280 / PREVIEW_DECODE_DIV)
#define PREVIEW_DECODE_H (1024 / PREVIEW_DECODE_DIV)

static uint8_t* previewRgb = nullptr;  // RGB565 scratch, allocated once
static int previewSrcW = 0;
static int previewSrcH = 0;

static bool decodePreviewColor(const camera_fb_t* fb) {
  const int w = (int)fb->width / PREVIEW_DECODE_DIV;
  const int h = (int)fb->height / PREVIEW_DECODE_DIV;
  if (w <= 0 || h <= 0) return false;
  if (w > PREVIEW_DECODE_W || h > PREVIEW_DECODE_H) return false;

  if (!previewRgb) {
    previewRgb = (uint8_t*)ps_malloc((size_t)PREVIEW_DECODE_W *
                                     PREVIEW_DECODE_H * sizeof(uint16_t));
    if (!previewRgb) return false;
  }

  if (!jpg2rgb565(fb->buf, fb->len, previewRgb, PREVIEW_JPG_SCALE)) return false;

  // Compensate the block-average decode's flat histogram before the panel
  // sees it. Preview only; the still pipeline never reads this buffer.
  previewToneInit();
  previewToneApply((uint16_t*)previewRgb, w * h);

  previewSrcW = w;
  previewSrcH = h;
  return true;
}

// Draw one decoded frame on the TFT. Downscaling and letterboxing are shared
// by every mode; the image processing itself is selected at compile time via
// PREVIEW_MODE (see preview.h).
void drawPreview(const uint16_t* img, int w, int h) {
  if (!tftReady) return;
  static PreviewFrame frame;  // px points at a PSRAM canvas, allocated once
  if (!frame.px) {
    frame.px = (uint16_t*)ps_malloc((size_t)PREVIEW_MAX_W * PREVIEW_MAX_H *
                                    sizeof(uint16_t));
    if (!frame.px) return;
  }
  previewPrepare(frame, img, w, h, PREVIEW_DRAW_W, PREVIEW_DRAW_H);
  if (frame.w <= 0 || frame.h <= 0) return;
  // previewPrepare centres inside the drawing box; offset the box itself so
  // it sits centred on the panel.
  frame.x += (SCREEN_WIDTH - PREVIEW_DRAW_W) / 2;
  frame.y += (SCREEN_HEIGHT - PREVIEW_DRAW_H) / 2;
  previewDraw(display, frame);

  // The saved-border state and active look belong to the JPEG pipeline, but
  // the viewfinder is the only always-on display, so mirror them here. Both
  // are drawn after the renderer, which owns the image and never the panel.
  if (jpegFilterGetBorder()) {
    display.drawRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, ST77XX_WHITE);
  }
  const FilterLook look = jpegFilterGetLook();
  if (look != FILTER_LOOK_NONE) {
    // 4x glyph cell is 24x32. The black fill keeps the initial readable over
    // the image; the 4 px inset leaves the border frame visible.
    const int x = SCREEN_WIDTH - 28;
    const int y = 4;
    display.fillRect(x, y, 24, 32, ST77XX_BLACK);
    display.setTextColor(ST77XX_WHITE);
    display.setTextSize(4);
    display.setCursor(x, y);
    display.print(jpegFilterLookName(look)[0]);
  }
}

// (drawTemp removed: temp-monitor mode replaced by camera stream)

// Photo index persistence. The next candidate is stored on the card itself, so
// a reboot resumes at the last used slot instead of rescanning from 0000, while
// a blank/new card has no file and starts fresh. The value is only a starting
// point: nextPhotoPath() still skips every occupied name, so a corrupted or
// hand-edited index can shift the numbering but can never overwrite a photo.
#define PHOTO_INDEX_FILE "/last_idx.txt"

static void loadPhotoIndex() {
  lastPhotoIdx = 0;
  File f = SD_MMC.open(PHOTO_INDEX_FILE, FILE_READ);
  if (!f) return;
  char buf[8];
  const size_t n = f.read((uint8_t*)buf, sizeof(buf) - 1);
  f.close();
  if (n == 0) return;
  buf[n] = '\0';
  const long v = strtol(buf, nullptr, 10);
  if (v >= 0 && v < 10000) lastPhotoIdx = (unsigned)v;
}

static void savePhotoIndex() {
  File f = SD_MMC.open(PHOTO_INDEX_FILE, FILE_WRITE);
  if (!f) return;
  char buf[8];
  const int n = snprintf(buf, sizeof(buf), "%u", lastPhotoIdx);
  if (n > 0) f.write((const uint8_t*)buf, (size_t)n);
  f.close();
}

bool initSD() {
  // 1-bit mode: D1-D3 are not wired on this board. The generic S3 variant has
  // no SDMMC pin defaults (BOARD_HAS_SDMMC is undefined), so begin() would
  // fail with "some SD pins are not set" unless the pins are supplied here.
  SD_MMC.setPins(39, 38, 40);  // CLK, CMD, D0
  if (!SD_MMC.begin("/sdcard", true)) {
    DBG("SD_MMC mount failed\n");
    return false;
  }
  uint8_t ct = SD_MMC.cardType();
  if (ct == CARD_NONE) {
    DBG("No SD card attached\n");
    return false;
  }
  DBG("SD card: %llu MB\n", SD_MMC.cardSize() / (1024ULL * 1024ULL));
  loadPhotoIndex();
  return true;
}

// Re-try mounting after a card is inserted at runtime.
bool retrySD() {
  SD_MMC.end();
  delay(50);
  return initSD();
}

// Liveness probe for the mounted card. SD_MMC.cardType() is cached at mount
// time and keeps reporting the old type after the card is pulled, so a stat
// on the mounted root is used instead -- it actually hits the medium.
bool sdAlive() {
  return sdReady && SD_MMC.exists("/");
}

// Block until a card is mounted, showing status on the TFT. Used at boot and
// again whenever a card is pulled at runtime.
void waitForSD() {
  showText("SD card", "checking...");
  sdReady = initSD();
  unsigned int waits = 0;
  while (!sdReady) {
    char line[20];
    snprintf(line, sizeof(line), "waiting %us", waits * 2);
    showText("NO SD CARD", (waits >= 5) ? "FAT32 formatted?" : "Insert microSD",
             line);
    DBG("Waiting for SD card...\n");
    delay(2000);
    waits++;
    sdReady = retrySD();
  }
  sdFailStreak = 0;
  showText("SD card OK", "Ready to capture");
  DBG("SD card mounted\n");
  delay(600);
}

// Restart the stream, retrying a few times. The camera is no longer torn down
// for captures, so this only runs when the sensor itself wedges.
bool restartCamera() {
  for (int attempt = 0; attempt < 3; attempt++) {
    const char* mode = nullptr;
    if (cameraStart(&mode)) {
      lastFrameT = millis();
      frames = 0;
      lastFpsT = millis();
      return true;
    }
    delay(200);
  }
  return false;
}

// Find the next free /img_NNNN.jpg and write it into `out`. Returns false when
// all slots are taken. The scan remembers where it stopped, so a full card is
// not re-walked from index 0 on every shot.
bool nextPhotoPath(char* out, size_t outLen) {
  for (unsigned int i = 0; i < 10000; i++) {
    unsigned int n = (lastPhotoIdx + i) % 10000;
    snprintf(out, outLen, "/img_%04u.jpg", n);
    if (!SD_MMC.exists(out)) {
      lastPhotoIdx = n;
      return true;
    }
  }
  return false;
}

// Adapter so the JPEG pipeline can stream straight into an open SD file.
struct FileSink {
  File* file;
  bool failed;
};

static size_t fileSinkWrite(void* arg, const uint8_t* data, size_t len) {
  FileSink* s = (FileSink*)arg;
  const size_t n = s->file->write(data, len);
  if (n != len) s->failed = true;
  return n;
}

#if EXIF_ENABLED
// Insert the APP1 segment after SOI on the first write. The description is
// patched in place after the encode, when the encode and total timings exist;
// the image data itself is never touched. The return value stays the number of
// JPEG bytes consumed, so jpegFilterStream's pass-through length check and its
// `written` counter keep their meaning (the file is EXIF_APP1_BYTES larger).
struct ExifSink {
  FileSink* file;
  uint8_t app1[EXIF_APP1_BYTES];
  char desc[EXIF_DESC_SIZE];
  bool headerDone;
};

static ExifSink exifSink;

static size_t exifSinkWrite(void* arg, const uint8_t* data, size_t len) {
  ExifSink* s = (ExifSink*)arg;
  if (!s->headerDone) {
    s->headerDone = true;
    return exifWriteFirst(fileSinkWrite, s->file, data, len, s->app1,
                          &s->file->failed);
  }
  return fileSinkWrite(s->file, data, len);
}
#endif

// Outcome of a still capture, so each failure gets an honest message.
enum PhotoResult {
  PHOTO_OK,
  PHOTO_CAM_FAIL,
  PHOTO_NO_SPACE,
  PHOTO_INDEX_FULL,
  PHOTO_WRITE_FAIL,
  PHOTO_FILTER_FAIL,
};

#if CAPTURE_TIMING
// TEMP diagnostic: one line per shot, read the card on a PC.
static void logCaptureTiming(const char* path) {
  DBG("timing %s fb=%lu dec=%lu stats=%lu look=%lu sharp=%lu enc=%lu close=%lu total=%lu\n",
      path,
      (unsigned long)gJpegCaptureTiming.fbMs,
      (unsigned long)gJpegCaptureTiming.decodeMs,
      (unsigned long)gJpegCaptureTiming.statsMs,
      (unsigned long)gJpegCaptureTiming.lookMs,
      (unsigned long)gJpegCaptureTiming.sharpenMs,
      (unsigned long)gJpegCaptureTiming.encodeMs,
      (unsigned long)gJpegCaptureTiming.closeMs,
      (unsigned long)gJpegCaptureTiming.totalMs);
  File t = SD_MMC.open("/timing.txt", FILE_APPEND);
  if (!t) return;
  t.printf("%s mhz=%lu fb=%lu dec=%lu stats=%lu look=%lu sharp=%lu enc=%lu close=%lu total=%lu\n",
           path,
           (unsigned long)getCpuFrequencyMhz(),
           (unsigned long)gJpegCaptureTiming.fbMs,
           (unsigned long)gJpegCaptureTiming.decodeMs,
           (unsigned long)gJpegCaptureTiming.statsMs,
           (unsigned long)gJpegCaptureTiming.lookMs,
           (unsigned long)gJpegCaptureTiming.sharpenMs,
           (unsigned long)gJpegCaptureTiming.encodeMs,
           (unsigned long)gJpegCaptureTiming.closeMs,
           (unsigned long)gJpegCaptureTiming.totalMs);
  t.close();
}
#endif

// Capture one JPEG and store it on the card. Fills `name` with the path used.
// The viewfinder stream is already SXGA JPEG, so a still is just the next
// frame: no re-init and no AWB/AEC settle.
PhotoResult captureStill(char* name, size_t nameLen) {
  name[0] = '\0';

  const uint32_t tCapture = millis();
  memset(&gJpegCaptureTiming, 0, sizeof(gJpegCaptureTiming));

  PhotoResult result = PHOTO_CAM_FAIL;
  camera_fb_t* fb = esp_camera_fb_get();
  gJpegCaptureTiming.fbMs = millis() - tCapture;
  if (!fb || fb->format != PIXFORMAT_JPEG || fb->len == 0) {
    DBG("Still capture failed (fmt=%d len=%u)\n",
        fb ? (int)fb->format : -1, fb ? (unsigned)fb->len : 0u);
    result = PHOTO_CAM_FAIL;
  } else {
    // The pipeline streams its output straight into the file, so the encoded
    // JPEG is never held in RAM -- peak PSRAM stays well inside the 8 MB
    // module. With look NONE and no border this is a single write of the
    // camera buffer, with no decode or re-encode at all.
    char path[24];
    if (!nextPhotoPath(path, sizeof(path))) {
      DBG("Photo index exhausted\n");
      result = PHOTO_INDEX_FULL;
    } else {
      // The exact size is unknown before encoding, so reserve against an
      // upper bound rather than discovering a full card mid-write.
      const size_t worst = jpegFilterWorstCaseBytes(fb);
      const uint64_t freeBytes = SD_MMC.totalBytes() - SD_MMC.usedBytes();
      if (freeBytes < (uint64_t)worst + 4096) {
        DBG("Not enough space: %llu free, %u needed\n", freeBytes, (unsigned)worst);
        result = PHOTO_NO_SPACE;
      } else {
        File f = SD_MMC.open(path, FILE_WRITE);
        if (!f) {
          DBG("Open %s failed\n", path);
          result = PHOTO_WRITE_FAIL;
        } else {
          FileSink sink = { &f, false };
          JpegWriteFn writeFn = fileSinkWrite;
          void* writeArg = &sink;
#if EXIF_ENABLED
          exifSink.file = &sink;
          exifSink.headerDone = false;
          exifBuild(exifSink.app1);
          writeFn = exifSinkWrite;
          writeArg = &exifSink;
#endif
          size_t written = 0;
          uint16_t ow = 0, oh = 0;
          const bool okFilter = jpegFilterStream(fb, JPEG_REENCODE_QUALITY, writeFn,
                                                 writeArg, &written, &ow, &oh);

          // Patch the description after the encode, before close. A failed
          // patch leaves a valid JPEG with zeroed timings; a failed first write
          // has already set sink.failed and the file is removed below.
#if EXIF_ENABLED
          if (okFilter && !sink.failed) {
            f.flush();
            ExifInfo info = {};
            info.look = jpegFilterLookName(jpegFilterGetLook());
            info.border = jpegFilterGetBorder();
            info.inset = info.border ? JPEG_FILTER_INSET_PX : 0;
            info.srcW = (int)fb->width;
            info.srcH = (int)fb->height;
            info.outW = (int)ow;
            info.outH = (int)oh;
            info.quality = (jpegFilterGetLook() != FILTER_LOOK_NONE ||
                            jpegFilterGetBorder())
                               ? JPEG_REENCODE_QUALITY
                               : 0;  // 0 = pass-through, no re-encode
            info.srcBytes = fb->len;
            info.fbMs = gJpegCaptureTiming.fbMs;
            info.decodeMs = gJpegCaptureTiming.decodeMs;
            info.statsMs = gJpegCaptureTiming.statsMs;
            info.lookMs = gJpegCaptureTiming.lookMs;
            info.sharpenMs = gJpegCaptureTiming.sharpenMs;
            info.encodeMs = gJpegCaptureTiming.encodeMs;
            info.totalMs = millis() - tCapture;
            exifFormatDescription(exifSink.desc, sizeof(exifSink.desc), info);
            if (!f.seek(EXIF_DESC_FILE_OFFSET) ||
                f.write((const uint8_t*)exifSink.desc, sizeof(exifSink.desc)) !=
                    sizeof(exifSink.desc) ||
                !f.seek(0, SeekEnd)) {
              DBG("EXIF patch failed on %s\n", path);
            }
          }
#endif
          const uint32_t tClose = millis();
          f.close();
          gJpegCaptureTiming.closeMs = millis() - tClose;
          gJpegCaptureTiming.totalMs = millis() - tCapture;
#if CAPTURE_TIMING
          logCaptureTiming(path);
#endif
          if (!okFilter) {
            SD_MMC.remove(path);
            DBG("JPEG filter failed\n");
            result = PHOTO_FILTER_FAIL;
          } else if (sink.failed || written == 0) {
            // Never leave a truncated JPEG behind: it would look like a valid
            // photo and permanently consume a name slot.
            SD_MMC.remove(path);
            DBG("Short write on %s (%u bytes) -- removed\n", path, (unsigned)written);
            result = PHOTO_WRITE_FAIL;
          } else {
            const size_t fileBytes =
                written + (EXIF_ENABLED ? EXIF_APP1_BYTES : 0);
            snprintf(name, nameLen, "%s", path);
            DBG("Saved %s (%u bytes, %ux%u)\n", path, (unsigned)fileBytes,
                (unsigned)ow, (unsigned)oh);
            result = PHOTO_OK;
          }
        }
      }
    }
  }
  if (fb) esp_camera_fb_return(fb);
  if (result == PHOTO_OK) savePhotoIndex();
  return result;
}

void savePhoto() {
  // Cheap pre-checks first: a card that vanished a moment ago should not cost
  // a camera teardown plus an 800 ms warm-up before finding out.
  if (!sdReady || !sdAlive()) {
    DBG("savePhoto: SD unavailable\n");
    SD_MMC.end();
    sdReady = false;
    waitForSD();
    return;
  }

  showText("Capturing", "SXGA JPEG");

  char name[24];
  PhotoResult result = captureStill(name, sizeof(name));

  switch (result) {
    case PHOTO_OK:         showText("Saved", name); break;
    case PHOTO_NO_SPACE:   showText("SD FAILED", "SD card full"); break;
    case PHOTO_INDEX_FULL: showText("SD FAILED", "10000 files"); break;
    case PHOTO_WRITE_FAIL: showText("SD FAILED", "SD write error"); break;
    case PHOTO_FILTER_FAIL: showText("SD FAILED", "filter error"); break;
    case PHOTO_CAM_FAIL:
    default:               showText("CAM FAILED", "camera error"); break;
  }
  delay(result == PHOTO_OK ? 900 : 1200);

  // A failed grab is left to recoverCamera() on the next loop iteration.
}

// Recover a camera that has stopped delivering frames. Only acts once the
// stall exceeds CAM_STALL_MS, and backs off between successive attempts.
bool recoverCamera() {
  if (millis() - lastFrameT < CAM_STALL_MS) return false;

  static unsigned int restarts = 0;
  char line[20];
  snprintf(line, sizeof(line), "attempt %u", restarts + 1);
  DBG("Viewfinder stalled -- restarting camera (attempt %u)\n", restarts + 1);
  showText("Restarting", line);

  if (restartCamera()) {
    restarts = 0;
    lastFrameT = millis();
    return true;
  }

  restarts++;
  // Use explicit steps rather than shifting by restarts - 1: the recovery
  // delay stays defined even if the counter update order changes. delay()
  // intentionally blocks the viewfinder and shutter during this backoff.
  const unsigned int multiplier =
      (restarts <= 1) ? 1 :
      (restarts == 2) ? 2 :
      (restarts == 3) ? 4 : 8;
  unsigned long backoff = CAM_BACKOFF_MIN_MS * multiplier;
  if (backoff > CAM_BACKOFF_MAX_MS) backoff = CAM_BACKOFF_MAX_MS;
  snprintf(line, sizeof(line), "retry %lus", backoff / 1000);
  DBG("Camera restart failed -- backing off %lu ms\n", backoff);
  showText("Offline", line);
  delay(backoff);
  return false;
}

void streamFrame() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    recoverCamera();
    delay(5);
    return;
  }
  lastFrameT = millis();
  if (fb->format != PIXFORMAT_JPEG) {
    DBG("Unexpected format %d\n", (int)fb->format);
    esp_camera_fb_return(fb);
    return;
  }
  // A status screen or toast may still be on the panel, and the preview only
  // covers its 200x160 box. Blank once before the next preview frame; the
  // flag is set by showText()/showFilterToast() and cleared here.
  if (tftReady && panelNeedsClear) {
    display.fillScreen(ST77XX_BLACK);
    panelNeedsClear = false;
  }
  // Decode at 1/8 scale and draw -- ~136 ms decode + ~20 ms draw per frame on
  // the S3 (measured), so the viewfinder lands at ~5 fps on the SXGA stream.
#if PREVIEW_DECODE_ENABLED
  // Marker: if the panel shows this and then resets, the frame grab worked and
  // the decoder is the culprit.
  static bool firstFrameShown = false;
  if (!firstFrameShown) {
    firstFrameShown = true;
    showText("Frame OK", "decoding...");
  }
  if (decodePreviewColor(fb)) {
    drawPreview((const uint16_t*)previewRgb, previewSrcW, previewSrcH);
  }
#endif
  esp_camera_fb_return(fb);

  frames++;
  unsigned long now = millis();
  if (now - lastFpsT >= 5000) {
    float fps = (float)frames * 1000.0f / (float)(now - lastFpsT);
    DBG("TFT viewfinder: %.1f fps\n", fps);
    frames = 0;
    lastFpsT = now;
  }
}

// Never give up on the camera: an init failure is usually transient (brownout
// or slow sensor power-up), so retry with a visible counter instead of
// halting and forcing a manual reset.
void waitForCamera() {
  unsigned int attempt = 0;
  for (;;) {
    char line[20];
    snprintf(line, sizeof(line), "attempt %u", attempt + 1);
    showText("Camera", attempt == 0 ? "starting" : line);
    const char* mode = nullptr;
    if (cameraStart(&mode)) {
      showText("Camera OK", mode);
      DBG("Camera ready at %s\n", mode);
      delay(400);
      return;
    }
    DBG("Camera init failed (attempt %u)\n", attempt + 1);
    attempt++;
    delay(1000);
  }
}

void setup() {
  // DBG() goes to the USB-C CDC port, so it owns no GPIO and always runs.
#if DBG_ENABLED
  Serial.begin(115200);
  delay(200);
#endif

  // ST7789 panel. SPI.begin() with explicit pins MUST run before
  // display.init(): Adafruit's initSPI() calls SPI.begin() with no arguments,
  // and the core's default FSPI pins on the S3 are GPIO12/11/13 -- camera
  // data lines. A bus that is already begun keeps its pins, so the explicit
  // call wins. There is no SPI probe for the panel (write-only, no MISO), so
  // init cannot fail into a diagnostic path the way the OLED could.
  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  display.init(240, 320);  // native portrait dimensions; rotation below
  display.setRotation(1);  // landscape: SXGA fits 300x240, XGA/SVGA/VGA 320x240
  display.setSPISpeed(TFT_SPI_FREQ);
  display.fillScreen(ST77XX_BLACK);
  tftReady = true;
  // Clone-variance knobs, only if the shipped module misbehaves (see README):
  //   display.invertDisplay(true);      // inverted colours on some clones
  //   renderer-side R/B swap            // R/B swapped (MADCTL BGR glass)

  char info[32];
  snprintf(info, sizeof(info), "ESP32-S3 PSRAM %u MB",
           (unsigned)(ESP.getPsramSize() / (1024 * 1024)));
  showText("lo-fi Cam", info, resetReasonStr());
  delay(1500);  // long enough to actually read the two diagnostic lines

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // Filter button: active-low momentary to GND on GPIO14. Attach the ISR
  // before the SD wait so a press during that wait is queued and applied once
  // the main loop resumes.
  pinMode(FILTER_BUTTON_PIN, INPUT_PULLUP);
  filterBtnLevel = gpio_get_level((gpio_num_t)FILTER_BUTTON_PIN) != 0;
  if (!filterBtnLevel) {
    // Button already held at boot: measure its release from now, not from 0.
    filterBtnPressed = true;
    filterBtnPressMs = (uint32_t)(esp_timer_get_time() / 1000);
  }
  attachInterrupt(digitalPinToInterrupt(FILTER_BUTTON_PIN), filterButtonIsr,
                  CHANGE);
  loadFilterSelection();

  // ---- SD card is required: block here until one is inserted ----
  waitForSD();

  waitForCamera();

  // Validate the PIE kernel once per boot while the timing build is on.
#if CAPTURE_TIMING && USM_SIMD_ENABLED
  DBG("SIMD selftest %s\n", usmSimdSelfTest() ? "OK" : "FAIL");
#endif

  lastFrameT = millis();
  lastFpsT = millis();
}

void loop() {
  // Drain all filter-button events before reading the shutter. Applying the
  // net effect (short presses mod the look count, long presses toggle parity)
  // keeps two taps during a capture from being collapsed into one.
  noInterrupts();
  const uint8_t shortCount = filterBtnShortCount;
  const uint8_t longCount = filterBtnLongCount;
  filterBtnShortCount = 0;
  filterBtnLongCount = 0;
  interrupts();
  if (shortCount || longCount) applyFilterEvents(shortCount, longCount);

  bool btn = digitalRead(BUTTON_PIN);
  unsigned long now = millis();

  // Runtime card monitoring. A pulled card stops the viewfinder and waits,
  // matching the boot behaviour, then auto-recovers when it is reinserted.
  // Two consecutive failures are required so a transient I/O hiccup does not
  // trigger a needless remount.
  if ((now - lastSdCheck) > 1000) {
    lastSdCheck = now;
    if (sdAlive()) {
      sdFailStreak = 0;
    } else if (++sdFailStreak >= 2) {
      sdFailStreak = 0;
      DBG("SD card removed -- waiting for reinsertion\n");
      SD_MMC.end();
      sdReady = false;
      waitForSD();
      frames = 0;
      lastFpsT = millis();
    }
  }

  // Active-low button with 50 ms debounce; capture on press edge.
  if (!btn && btnPrev && (now - lastBtnT) > 50) {
    lastBtnT = now;
    DBG("Button pressed -> capture\n");
    savePhoto();
    // savePhoto() blocks while the capture is written and the result is shown.
    // Sample the level again so a held button cannot become a fresh press edge
    // on the next loop iteration when btnPrev is updated below.
    btn = digitalRead(BUTTON_PIN);
  }
  btnPrev = btn;

  // Hold the toast on screen without blocking: the shutter and SD probe above
  // still run, so a quick shutter tap during the toast is not lost.
  if ((long)(millis() - filterToastUntil) < 0) {
    delay(10);
    return;
  }
  streamFrame();
}
