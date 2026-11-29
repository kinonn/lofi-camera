#pragma once
#include <Arduino.h>
#include <img_converters.h>
#include <esp_camera.h>
#include <esp32-hal-psram.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include "preview.h"

// ---------------------------------------------------------------------------
// Viewfinder decode worker.
//
// The 1/8 JPEG decode costs ~136 ms -- as long as the sensor's SXGA frame
// period (~135 ms) -- so decoding on the loop core serialises sensor and
// decode and caps the preview at ~5 fps. This persistent core-0 task runs the
// decode while the loop draws the previous result, so the viewfinder is
// limited by the sensor (~7.3 fps ceiling) instead of decode + draw.
//
// The worker never touches esp_camera buffers: the loop copies the JPEG into
// one PSRAM scratch buffer and returns the frame immediately. That keeps the
// recovery path (esp_camera_deinit during a restart) safe across cores.
// Everything is allocated once in previewWorkerStart(); per-frame allocation
// stays forbidden.
//
// Usage from the loop, once per frame:
//   previewWorkerSubmit(fb);      // copies, bounded wait; false = frame dropped
//   int w, h; const uint16_t* px = previewWorkerClaim(&w, &h);
//   if (px) { previewToneApply((uint16_t*)px, w * h);  // tone on this side
//             drawPreview(px, w, h); previewWorkerRelease(); }
// ---------------------------------------------------------------------------

// Selected with a macro because JPG_SCALE_* are enum values, not #defines.
// 1/8 emits one sample per 8x8 block (the block average, which PREVIEW_CONTRAST
// compensates); 1/4 keeps 2x2 samples and is visibly sharper but was measured
// as an unusable frame rate, so 8 stays the default.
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

// Scratch sizes for the largest runtime mode (SXGA 1280x1024); the camera
// ladder can drop to smaller modes, which decode into the same buffers.
#define PREVIEW_DECODE_W (1280 / PREVIEW_DECODE_DIV)
#define PREVIEW_DECODE_H (1024 / PREVIEW_DECODE_DIV)

// SXGA q6 frames measure ~100-140 KB. A larger frame skips the preview update
// instead of overflowing the copy buffer.
#ifndef PREVIEW_JPEG_MAX
#define PREVIEW_JPEG_MAX (200 * 1024)
#endif

#ifndef PREVIEW_WORKER_STACK
#define PREVIEW_WORKER_STACK 8192
#endif
#ifndef PREVIEW_WORKER_PRIO
#define PREVIEW_WORKER_PRIO 4
#endif

// Decoded frames ready to draw. Three slots so the worker can always fill one
// while the loop draws another; two would make the worker wait for the draw
// (~20 ms) on every frame, dropping the pipeline below the sensor rate.
#define PREVIEW_WORKER_SLOTS 3

struct PreviewJob {
  int len;  // JPEG bytes in the scratch copy
  int w;    // decoded width (already divided by PREVIEW_DECODE_DIV)
  int h;    // decoded height
};

static uint8_t* previewJpegBuf = nullptr;
static uint16_t* previewSlotPx[PREVIEW_WORKER_SLOTS];
static int previewSlotW[PREVIEW_WORKER_SLOTS];
static int previewSlotH[PREVIEW_WORKER_SLOTS];
static QueueHandle_t previewFreeQ = nullptr;   // slot indices ready to decode
static QueueHandle_t previewReadyQ = nullptr;  // slot indices ready to draw
static SemaphoreHandle_t previewJpegFree = nullptr;  // copy buffer ownership
static SemaphoreHandle_t previewJobReady = nullptr;  // new job posted
static TaskHandle_t previewTask = nullptr;
static PreviewJob previewPendingJob;  // written under previewJpegFree
static bool previewStarted = false;
static int previewClaimSlot = -1;

static void previewWorkerTask(void*) {
  for (;;) {
    if (xSemaphoreTake(previewJobReady, portMAX_DELAY) != pdTRUE) continue;
    const PreviewJob job = previewPendingJob;
    int slot = -1;
    // Blocking here is safe: the worker holds no camera frame and the loop
    // keeps drawing/releasing slots, so this always resolves.
    if (xQueueReceive(previewFreeQ, &slot, portMAX_DELAY) != pdTRUE) {
      xSemaphoreGive(previewJpegFree);
      continue;
    }
    const bool ok = jpg2rgb565(previewJpegBuf, (size_t)job.len,
                               (uint8_t*)previewSlotPx[slot], PREVIEW_JPG_SCALE);
    if (ok) {
      previewSlotW[slot] = job.w;
      previewSlotH[slot] = job.h;
      xQueueSend(previewReadyQ, &slot, 0);
    } else {
      xQueueSend(previewFreeQ, &slot, 0);
    }
    xSemaphoreGive(previewJpegFree);
  }
}

// Once-only setup. Returns false when the PSRAM buffers or the task could not
// be created; the caller then runs without a viewfinder image instead of
// failing the whole unit.
static bool previewWorkerStart(void) {
  if (previewStarted) return true;
  bool ok = true;
  previewJpegBuf = (uint8_t*)ps_malloc(PREVIEW_JPEG_MAX);
  if (!previewJpegBuf) ok = false;
  for (int i = 0; ok && i < PREVIEW_WORKER_SLOTS; i++) {
    previewSlotPx[i] = (uint16_t*)ps_malloc((size_t)PREVIEW_DECODE_W *
                                            PREVIEW_DECODE_H * sizeof(uint16_t));
    if (!previewSlotPx[i]) ok = false;
  }
  if (ok) {
    previewFreeQ = xQueueCreate(PREVIEW_WORKER_SLOTS, sizeof(int));
    previewReadyQ = xQueueCreate(PREVIEW_WORKER_SLOTS, sizeof(int));
    previewJpegFree = xSemaphoreCreateBinary();
    previewJobReady = xSemaphoreCreateBinary();
    ok = previewFreeQ && previewReadyQ && previewJpegFree && previewJobReady;
  }
  if (ok) {
    for (int i = 0; i < PREVIEW_WORKER_SLOTS; i++) xQueueSend(previewFreeQ, &i, 0);
    xSemaphoreGive(previewJpegFree);
    previewToneInit();
    ok = xTaskCreatePinnedToCore(previewWorkerTask, "preview", PREVIEW_WORKER_STACK,
                                 nullptr, PREVIEW_WORKER_PRIO, &previewTask, 0) == pdPASS;
  }
  if (!ok) {
    for (int i = 0; i < PREVIEW_WORKER_SLOTS; i++) {
      free(previewSlotPx[i]);
      previewSlotPx[i] = nullptr;
    }
    free(previewJpegBuf);
    previewJpegBuf = nullptr;
    return false;
  }
  previewStarted = true;
  return true;
}

// Copy the frame into the shared scratch and hand it to the worker. The wait
// is bounded but generous: when the worker is the bottleneck the loop should
// throttle to the decode rate smoothly instead of retrying a sensor period
// later (that retry gap cost ~20 ms per frame and halved the drawn rate).
// When the copy buffer is free the wait returns immediately.
static bool previewWorkerSubmit(const camera_fb_t* fb) {
  if (!previewStarted || !fb) return false;
  if (xSemaphoreTake(previewJpegFree, pdMS_TO_TICKS(100)) != pdTRUE) {
    return false;
  }
  const int w = (int)fb->width / PREVIEW_DECODE_DIV;
  const int h = (int)fb->height / PREVIEW_DECODE_DIV;
  if (fb->format != PIXFORMAT_JPEG || fb->len > PREVIEW_JPEG_MAX ||
      w <= 0 || h <= 0 || w > PREVIEW_DECODE_W || h > PREVIEW_DECODE_H) {
    xSemaphoreGive(previewJpegFree);
    return false;
  }
  memcpy(previewJpegBuf, fb->buf, fb->len);
  previewPendingJob.len = (int)fb->len;
  previewPendingJob.w = w;
  previewPendingJob.h = h;
  xSemaphoreGive(previewJobReady);
  return true;
}

// Newest decoded frame, or nullptr. The claimed slot stays reserved until
// previewWorkerRelease(), so the worker cannot overwrite it mid-draw.
// The short bounded wait absorbs the ~5 ms race where a decode finishes just
// after a frame was grabbed; without it every second frame is skipped and the
// drawn rate halves.
static const uint16_t* previewWorkerClaim(int* w, int* h) {
  if (!previewStarted || previewClaimSlot >= 0) return nullptr;
  int slot = -1;
  if (xQueueReceive(previewReadyQ, &slot, pdMS_TO_TICKS(100)) != pdTRUE) return nullptr;
  previewClaimSlot = slot;
  *w = previewSlotW[slot];
  *h = previewSlotH[slot];
  return previewSlotPx[slot];
}

static void previewWorkerRelease(void) {
  if (previewClaimSlot < 0) return;
  const int slot = previewClaimSlot;
  previewClaimSlot = -1;
  xQueueSend(previewFreeQ, &slot, 0);
}

// Drop undrawn decoded frames. Used when the panel was blanked for a status
// screen: a frame decoded before the toast must not flash after the blank.
static void previewWorkerDiscard(void) {
  if (!previewStarted) return;
  int slot;
  while (xQueueReceive(previewReadyQ, &slot, 0) == pdTRUE) {
    xQueueSend(previewFreeQ, &slot, 0);
  }
}
