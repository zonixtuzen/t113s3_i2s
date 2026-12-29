/*
 * SFF-FMDAC ESP32 - Mono Test Build (L=IO03, WR=IO27, TX=IO01)
 *   + 16-byte aligned DmaDescSlot + TFT_eSPI Status + 30s Auto-Stop
 *   + SD Full Log + DMA Descriptor/Register Snapshots + Serial Dump on Finish
 *   + DMA burst enable (outdscr_burst_en / out_data_burst_en) + descriptor validation
 *
 * GPIO:
 *   Left PFM  : IO03 (I2S0O_DATA_OUT23, bit7)
 *   LCD WR    : IO27 (I2S0O_WS_OUT_IDX, inverted)
 *   Right PFM : Disabled
 *   UART TX   : IO01 (restored only after DMA/I2S0 stops)
 *   SD        : CS=5, SCK=18, MISO=19, MOSI=23
 *   AMP_EN    : 4 (HIGH disables amp)
 *   TFT       : Configured via TFT_eSPI User_Setup.h (independent SPI)
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include <math.h>
#include <string.h>
#include <stdarg.h>

#include "SFFAudioDSP.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sys/queue.h"

#include "driver/gpio.h"
#include "driver/periph_ctrl.h"
#include "esp_intr_alloc.h"
#include "esp_heap_caps.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"

#include "soc/i2s_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/lldesc.h"

// ============================================================
// GPIO & limits
// ============================================================

#define SD_CS_PIN           5
#define SD_SCK_PIN          18
#define SD_MISO_PIN         19
#define SD_MOSI_PIN         23

#define AMP_EN_PIN          4

#define LCD_WR_PIN          27
#define LCD_LEFT_PIN        3
#define UART_TX_PIN         1

#define LOG_FILE_PATH       "/fmdac_mono_log.txt"
static constexpr uint32_t MAX_PLAYBACK_MS = 30000UL;

// ============================================================
// DSP / PFM / DMA configuration
// ============================================================

static constexpr uint32_t DSP_UPSAMPLE = 4;
static constexpr uint32_t PFM_TICKS_PER_DSP_FRAME = 32;
static constexpr uint32_t PFM_BYTES_PER_INPUT_FRAME =
    DSP_UPSAMPLE * PFM_TICKS_PER_DSP_FRAME;

static constexpr uint32_t INPUT_FRAMES_PER_DMA_BUFFER = 31;
static constexpr uint32_t DMA_BUFFER_BYTES =
    INPUT_FRAMES_PER_DMA_BUFFER * PFM_BYTES_PER_INPUT_FRAME;
static constexpr uint32_t DMA_BUFFER_COUNT = 8;

static_assert(DMA_BUFFER_BYTES == 3968, "Unexpected DMA buffer size");
static_assert((DMA_BUFFER_BYTES & 3) == 0, "DMA buffer must be word aligned");
static_assert(DMA_BUFFER_BYTES <= 4092, "ESP32 DMA descriptor length too large");

// ============================================================
// Display & Status
// ============================================================

enum UiState : uint8_t {
  UI_INITIAL,
  UI_PLAYING,
  UI_FINISH,
  UI_ERROR
};

static TFT_eSPI tft;
static UiState uiState = UI_INITIAL;
static char lastErrorMsg[96] = {0};
static bool sdMounted = false;
static bool stoppedByTimeout = false;
static uint32_t playbackStartMs = 0;

// In-memory log buffer so errors before/after SD mount are still saved
static char logBuffer[4096];
static size_t logUsed = 0;

static void appendLog(const char *fmt, ...) {
  char line[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);

  const uint32_t ms = millis();
  char stamped[288];
  const int n = snprintf(stamped, sizeof(stamped), "[%lu ms] %s\n",
                         (unsigned long)ms, line);
  if (n <= 0) return;

  size_t len = (size_t)n;
  if (len >= sizeof(logBuffer)) len = sizeof(logBuffer) - 1;

  if (logUsed + len >= sizeof(logBuffer)) {
    const size_t drop = (logUsed + len) - (sizeof(logBuffer) - 1) + 256;
    if (drop < logUsed) {
      memmove(logBuffer, logBuffer + drop, logUsed - drop);
      logUsed -= drop;
    } else {
      logUsed = 0;
    }
  }
  memcpy(logBuffer + logUsed, stamped, len);
  logUsed += len;
  logBuffer[logUsed] = '\0';
}

// ============================================================
// WAV & stats state
// ============================================================

static File wavFile;
static SFFAudioDSP *audioDSP = nullptr;

static uint32_t inputRate = 0;
static uint32_t outputRate = 0;
static uint16_t inputBits = 16;
static uint16_t inputChannels = 2;
static uint32_t dataChunkSize = 0;
static uint32_t wavDataBytesRead = 0;

static uint64_t inputFramesProcessed = 0;
static uint64_t dspFramesGenerated = 0;
static uint64_t pfmTicksGenerated = 0;

static bool wavExhausted = false;
static bool dmaStarted = false;
static volatile bool playbackFinished = false;
static volatile uint32_t dmaErrorCount = 0;
static volatile uint32_t dmaEofCount = 0;
static volatile uint32_t dmaUnknownDescCount = 0;
static uint32_t producerRefillCount = 0;

// ============================================================
// DMA ring & error snapshots
// ============================================================

struct __attribute__((aligned(16))) DmaDescSlot {
  lldesc_t desc;
  uint32_t padding;
};

static_assert(sizeof(DmaDescSlot) == 16, "DmaDescSlot must be 16 bytes");

struct DmaErrorSnapshot {
  uint32_t tick;
  uint32_t reason;          // bit0: dscr_err, bit1: unknown_desc
  uint32_t eof_des_addr;
  uint32_t eof_bfr_des_addr;
  uint32_t out_link_val;
  uint32_t lc_conf_val;
  uint32_t int_raw_val;
  uint32_t int_st_val;
  uint32_t conf_val;
  uint32_t fifo_conf_val;
  int32_t  matched_idx;
};

static constexpr uint32_t DMA_SNAP_COUNT = 16;
static DmaErrorSnapshot dmaSnaps[DMA_SNAP_COUNT];
static volatile uint32_t dmaSnapWriteIdx = 0;
static volatile uint32_t dmaSnapCount = 0;

static uint8_t *dmaBuffers = nullptr;
static DmaDescSlot *dmaDescSlots = nullptr;
static intr_handle_t i2sInterruptHandle = nullptr;

static volatile uint32_t dmaFreeMask = 0;
static portMUX_TYPE dmaMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t finalBufferIndex = -1;

// ============================================================
// PFM state (Left only on IO03)
// ============================================================

static uint32_t pfmPhaseL = 0;

// ============================================================
// TFT helpers
// ============================================================

static void tftInit() {
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
}

static void tftDrawHeader() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(2);
  tft.drawString("SFF-FMDAC Mono PFM", 10, 8);
  tft.setTextSize(1);
  tft.drawLine(0, 34, 320, 34, TFT_WHITE);
}

static void tftDrawStatus() {
  tft.fillRect(0, 40, 320, 200, TFT_BLACK);

  tft.setTextSize(2);
  switch (uiState) {
    case UI_INITIAL:
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      tft.drawString("State: initial", 10, 48);
      break;
    case UI_PLAYING:
      tft.setTextColor(TFT_GREEN, TFT_BLACK);
      tft.drawString("State: playing", 10, 48);
      break;
    case UI_FINISH:
      tft.setTextColor(TFT_CYAN, TFT_BLACK);
      tft.drawString("State: finish", 10, 48);
      break;
    case UI_ERROR:
      tft.setTextColor(TFT_RED, TFT_BLACK);
      tft.drawString("State: ERROR", 10, 48);
      break;
  }

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Pins: L=IO03 WR=IO27 R=OFF TX=IO01", 10, 82);
  tft.drawString("WAV : " + String((unsigned long)wavDataBytesRead) + " / " +
                 String((unsigned long)dataChunkSize) + " bytes", 10, 104);
  tft.drawString("Rate: " + String((unsigned long)inputRate) + " -> " +
                 String((unsigned long)outputRate) + " Hz", 10, 124);
  tft.drawString("EOF : " + String((unsigned long)dmaEofCount) +
                 "  Refills: " + String((unsigned long)producerRefillCount), 10, 144);
  tft.drawString("DMA ERR: " + String((unsigned long)dmaErrorCount) +
                 "  UNK: " + String((unsigned long)dmaUnknownDescCount), 10, 164);

  if (uiState == UI_ERROR && lastErrorMsg[0] != '\0') {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString(String("ERR: ") + lastErrorMsg, 10, 194);
  } else if (uiState == UI_FINISH) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString(stoppedByTimeout ? "Stopped (30s) & logged"
                                    : "Log saved: /fmdac_mono_log.txt", 10, 194);
  }
}

static void setError(const char *msg) {
  snprintf(lastErrorMsg, sizeof(lastErrorMsg), "%s", msg);
  uiState = UI_ERROR;
  appendLog("ERROR: %s", msg);
  tftDrawStatus();
}

// ============================================================
// SD log writer & Serial dump
// ============================================================

static bool writeFullLogToSd() {
  const uint32_t elapsedMs = (playbackStartMs > 0) ? (millis() - playbackStartMs) : 0;

  appendLog("SUMMARY elapsed_ms=%lu timeout=%d wav=%lu/%lu in=%llu dsp=%llu ticks=%llu refills=%lu eof=%lu err=%lu unk=%lu snaps=%lu",
            (unsigned long)elapsedMs,
            stoppedByTimeout ? 1 : 0,
            (unsigned long)wavDataBytesRead,
            (unsigned long)dataChunkSize,
            (unsigned long long)inputFramesProcessed,
            (unsigned long long)dspFramesGenerated,
            (unsigned long long)pfmTicksGenerated,
            (unsigned long)producerRefillCount,
            (unsigned long)dmaEofCount,
            (unsigned long)dmaErrorCount,
            (unsigned long)dmaUnknownDescCount,
            (unsigned long)dmaSnapWriteIdx);

  if (!sdMounted) {
    setError("SD not mounted for log");
    return false;
  }

  SD.remove(LOG_FILE_PATH);
  File f = SD.open(LOG_FILE_PATH, FILE_WRITE);
  if (!f) {
    setError("open log file failed");
    return false;
  }

  f.println("=== SFF-FMDAC ESP32 Mono PFM Log (L=IO03, WR=IO27) ===");
  f.printf("Final State       : %s\n",
           (uiState == UI_FINISH)  ? "finish" :
           (uiState == UI_ERROR)   ? "error" :
           (uiState == UI_PLAYING) ? "playing" : "initial");
  f.printf("Stop Reason       : %s\n",
           stoppedByTimeout ? "30s timeout" :
           (uiState == UI_ERROR) ? "error" : "EOF");
  f.printf("Elapsed (ms)      : %lu\n", (unsigned long)elapsedMs);
  f.printf("Last Error        : %s\n", lastErrorMsg[0] ? lastErrorMsg : "none");
  f.printf("WAV Rate / Ch / B : %lu Hz / %u / %u-bit\n",
           (unsigned long)inputRate, inputChannels, inputBits);
  f.printf("WAV Bytes Read    : %lu / %lu\n",
           (unsigned long)wavDataBytesRead, (unsigned long)dataChunkSize);
  f.printf("Input Frames      : %llu\n", (unsigned long long)inputFramesProcessed);
  f.printf("DSP Frames (4x)   : %llu\n", (unsigned long long)dspFramesGenerated);
  f.printf("PFM Ticks         : %llu\n", (unsigned long long)pfmTicksGenerated);
  f.printf("Producer Refills   : %lu\n", (unsigned long)producerRefillCount);
  f.printf("DMA EOF Count     : %lu\n", (unsigned long)dmaEofCount);
  f.printf("DMA Errors        : %lu\n", (unsigned long)dmaErrorCount);
  f.printf("DMA Unknown Desc  : %lu\n", (unsigned long)dmaUnknownDescCount);

  f.printf("DMA Ring Base     : 0x%08lX (count=%lu, bytes=%lu, slot=%u)\n",
           (unsigned long)(uintptr_t)dmaDescSlots,
           (unsigned long)DMA_BUFFER_COUNT,
           (unsigned long)DMA_BUFFER_BYTES,
           (unsigned)sizeof(DmaDescSlot));
  if (dmaDescSlots) {
    for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
      const lldesc_t &d = dmaDescSlots[i].desc;
      f.printf("  desc[%lu] @ 0x%08lX (slot @ 0x%08lX) -> buf 0x%08lX next 0x%08lX len=%u owner=%u eof=%u\n",
               (unsigned long)i,
               (unsigned long)(uintptr_t)&d,
               (unsigned long)(uintptr_t)&dmaDescSlots[i],
               (unsigned long)(uintptr_t)d.buf,
               (unsigned long)(uintptr_t)d.qe.stqe_next,
               (unsigned)d.length,
               (unsigned)d.owner,
               (unsigned)d.eof);
    }
  }

  uint32_t snapWriteSnapshot;
  uint32_t snapCountSnapshot;
  portENTER_CRITICAL(&dmaMux);
  snapWriteSnapshot = dmaSnapWriteIdx;
  snapCountSnapshot = dmaSnapCount;
  portEXIT_CRITICAL(&dmaMux);

  const uint32_t startSeq = (snapWriteSnapshot > DMA_SNAP_COUNT)
                                ? (snapWriteSnapshot - DMA_SNAP_COUNT) : 0;
  f.printf("DMA Snapshots     : %lu (showing %lu)\n",
           (unsigned long)snapWriteSnapshot, (unsigned long)snapCountSnapshot);
  for (uint32_t k = 0; k < snapCountSnapshot; ++k) {
    const uint32_t seq = startSeq + k;
    const DmaErrorSnapshot &s = dmaSnaps[seq % DMA_SNAP_COUNT];
    f.printf("  #%lu tick=%lu reason=0x%lX idx=%ld eof_des=0x%08lX eof_bfr=0x%08lX "
             "out_link=0x%08lX lc_conf=0x%08lX int_raw=0x%08lX int_st=0x%08lX "
             "conf=0x%08lX fifo=0x%08lX\n",
             (unsigned long)seq,
             (unsigned long)s.tick,
             (unsigned long)s.reason,
             (long)s.matched_idx,
             (unsigned long)s.eof_des_addr,
             (unsigned long)s.eof_bfr_des_addr,
             (unsigned long)s.out_link_val,
             (unsigned long)s.lc_conf_val,
             (unsigned long)s.int_raw_val,
             (unsigned long)s.int_st_val,
             (unsigned long)s.conf_val,
             (unsigned long)s.fifo_conf_val);
  }

  f.println("--- Trace Log ---");
  f.write((const uint8_t *)logBuffer, logUsed);
  f.flush();
  f.close();
  return true;
}

static void dumpLogToSerial(bool sdOk) {
  // Restore IO01 back to UART TX only after DMA/I2S0 has been completely stopped.
  esp_rom_gpio_connect_out_signal(UART_TX_PIN, U0TXD_OUT_IDX, false, false);
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println("========== BEGIN SD LOG DUMP ==========");

  if (sdOk) {
    File f = SD.open(LOG_FILE_PATH, FILE_READ);
    if (f) {
      uint8_t buf[256];
      while (f.available()) {
        const size_t n = f.read(buf, sizeof(buf));
        if (n == 0) break;
        Serial.write(buf, n);
      }
      f.close();
    } else {
      Serial.println("ERROR: reopen log file failed, dumping RAM buffer:");
      Serial.write((const uint8_t *)logBuffer, logUsed);
    }
  } else {
    Serial.write((const uint8_t *)logBuffer, logUsed);
  }

  Serial.println();
  Serial.println("=========== END SD LOG DUMP ===========");
  Serial.flush();
}

// ============================================================
// WAV & PFM helpers
// ============================================================

static uint16_t readLE16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t readLE32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t decodeS24LE(const uint8_t *p) {
  int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
             ((uint32_t)p[2] << 16));
  if (v & 0x00800000) v |= (int32_t)0xFF000000;
  return v;
}

static inline float clampAudio(float x) {
  if (x > 0.999999f) return 0.999999f;
  if (x < -1.0f) return -1.0f;
  return x;
}

static inline uint32_t audioToPfmIncrement(float x) {
  x = clampAudio(x);
  const int64_t offset = (int64_t)((double)x * 2147483647.0);
  int64_t inc = 2147483648LL + offset;
  if (inc < 1) inc = 1;
  if (inc > 4294967295LL) inc = 4294967295LL;
  return (uint32_t)inc;
}

static inline uint8_t makePfmByteMonoLeft(uint32_t incL) {
  const uint32_t oldL = pfmPhaseL;
  pfmPhaseL += incL;
  const uint8_t bitL = (pfmPhaseL < oldL) ? 1 : 0;
  // DATA_OUT23 -> IO03 (left). Right PFM disabled.
  return (uint8_t)(bitL << 7);
}

static bool parseWavHeader(File &f) {
  uint8_t h[44];
  if (f.read(h, sizeof(h)) != sizeof(h)) return false;
  if (memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4) ||
      memcmp(h + 12, "fmt ", 4) || memcmp(h + 36, "data", 4)) {
    return false;
  }
  const uint16_t format = readLE16(h + 20);
  inputChannels = readLE16(h + 22);
  inputRate = readLE32(h + 24);
  inputBits = readLE16(h + 34);
  dataChunkSize = readLE32(h + 40);

  if (format != 1 || (inputChannels != 1 && inputChannels != 2) ||
      (inputBits != 16 && inputBits != 24)) {
    return false;
  }
  if (inputRate != 44100 && inputRate != 48000) return false;
  return true;
}

static bool initSD() {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN, SPI, 20000000)) {
    sdMounted = false;
    return false;
  }
  sdMounted = true;
  return true;
}

static bool fillDmaBuffer(uint32_t index) {
  if (index >= DMA_BUFFER_COUNT || !dmaBuffers || !audioDSP) return false;

  uint8_t *dst = dmaBuffers + index * DMA_BUFFER_BYTES;
  const uint32_t bytesPerSample = inputBits / 8;
  const uint32_t bytesPerFrame = bytesPerSample * inputChannels;

  uint8_t raw[INPUT_FRAMES_PER_DMA_BUFFER * 6];
  memset(raw, 0, sizeof(raw));

  uint32_t framesRead = 0;
  if (!wavExhausted) {
    uint32_t remaining = dataChunkSize - wavDataBytesRead;
    uint32_t want = INPUT_FRAMES_PER_DMA_BUFFER * bytesPerFrame;
    if (want > remaining) want = remaining;

    if (want > 0) {
      const size_t got = wavFile.read(raw, want);
      wavDataBytesRead += (uint32_t)got;
      framesRead = (uint32_t)got / bytesPerFrame;
      if (got != want || framesRead < INPUT_FRAMES_PER_DMA_BUFFER ||
          wavDataBytesRead >= dataChunkSize) {
        wavExhausted = true;
      }
    } else {
      wavExhausted = true;
    }
  }

  uint32_t outPos = 0;
  for (uint32_t frame = 0; frame < INPUT_FRAMES_PER_DMA_BUFFER; ++frame) {
    float inL = 0.0f, inR = 0.0f;
    if (frame < framesRead) {
      const uint8_t *p = raw + frame * bytesPerFrame;
      if (inputBits == 16) {
        const int16_t l = (int16_t)readLE16(p);
        inL = (float)l / 32768.0f;
        inR = (inputChannels == 2) ? ((float)(int16_t)readLE16(p + 2) / 32768.0f) : inL;
      } else {
        const int32_t l = decodeS24LE(p);
        inL = (float)l / 8388608.0f;
        inR = (inputChannels == 2) ? ((float)decodeS24LE(p + 3) / 8388608.0f) : inL;
      }
      inputFramesProcessed++;
    }

    float outL4[4], outR4[4];
    audioDSP->process1xTo4x(inL, inR, outL4, outR4);

    for (uint32_t k = 0; k < DSP_UPSAMPLE; ++k) {
      const uint32_t incL = audioToPfmIncrement(outL4[k]);
      for (uint32_t t = 0; t < PFM_TICKS_PER_DSP_FRAME; ++t) {
        dst[outPos++] = makePfmByteMonoLeft(incL);
      }
      dspFramesGenerated++;
    }
  }

  pfmTicksGenerated += outPos;
  return wavExhausted;
}

static void IRAM_ATTR recordDmaSnapshot(uint32_t reason, int32_t idx) {
  portENTER_CRITICAL_ISR(&dmaMux);
  const uint32_t slot = dmaSnapWriteIdx % DMA_SNAP_COUNT;
  DmaErrorSnapshot &s = dmaSnaps[slot];
  s.tick             = xTaskGetTickCountFromISR();
  s.reason           = reason;
  s.eof_des_addr     = I2S0.out_eof_des_addr;
  s.eof_bfr_des_addr = I2S0.out_eof_bfr_des_addr;
  s.out_link_val     = I2S0.out_link.val;
  s.lc_conf_val      = I2S0.lc_conf.val;
  s.int_raw_val      = I2S0.int_raw.val;
  s.int_st_val       = I2S0.int_st.val;
  s.conf_val         = I2S0.conf.val;
  s.fifo_conf_val    = I2S0.fifo_conf.val;
  s.matched_idx      = idx;
  dmaSnapWriteIdx++;
  if (dmaSnapCount < DMA_SNAP_COUNT) dmaSnapCount++;
  portEXIT_CRITICAL_ISR(&dmaMux);
}

static void IRAM_ATTR i2sDmaIsr(void *arg) {
  (void)arg;

  if (I2S0.int_st.out_dscr_err) {
    dmaErrorCount++;
    recordDmaSnapshot(1, -1);
    I2S0.int_clr.out_dscr_err = 1;
  }

  if (I2S0.int_st.out_eof) {
    dmaEofCount++;
    const uint32_t completedDesc = I2S0.out_eof_des_addr;

    int32_t idx = -1;
    for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
      if ((uint32_t)&dmaDescSlots[i].desc == completedDesc) {
        idx = (int32_t)i;
        break;
      }
    }

    if (idx >= 0) {
      if (idx == finalBufferIndex) {
        playbackFinished = true;
        I2S0.conf.tx_start = 0;
        I2S0.out_link.stop = 1;
      } else {
        portENTER_CRITICAL_ISR(&dmaMux);
        dmaFreeMask |= (1UL << idx);
        portEXIT_CRITICAL_ISR(&dmaMux);
      }
    } else {
      dmaUnknownDescCount++;
      dmaErrorCount++;
      recordDmaSnapshot(2, idx);
    }

    I2S0.int_clr.out_eof = 1;
  }
}

static bool allocateDmaRing() {
  dmaBuffers = (uint8_t *)heap_caps_aligned_alloc(
      16,
      DMA_BUFFER_COUNT * DMA_BUFFER_BYTES,
      MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  dmaDescSlots = (DmaDescSlot *)heap_caps_aligned_alloc(
      16,
      DMA_BUFFER_COUNT * sizeof(DmaDescSlot),
      MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

  if (!dmaBuffers || !dmaDescSlots) return false;

  memset(dmaBuffers, 0, DMA_BUFFER_COUNT * DMA_BUFFER_BYTES);
  memset(dmaDescSlots, 0, DMA_BUFFER_COUNT * sizeof(DmaDescSlot));

  for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
    lldesc_t &d = dmaDescSlots[i].desc;
    d.size = DMA_BUFFER_BYTES;
    d.length = DMA_BUFFER_BYTES;
    d.offset = 0;
    d.sosf = 0;
    d.eof = 1;
    d.owner = 1;
    d.buf = dmaBuffers + i * DMA_BUFFER_BYTES;
    d.qe.stqe_next = &dmaDescSlots[(i + 1) % DMA_BUFFER_COUNT].desc;
  }

  // 描述符完整性检查
  for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
    lldesc_t &d = dmaDescSlots[i].desc;

    if (((uintptr_t)&d & 0x0F) != 0 ||
        ((uintptr_t)d.buf & 0x0F) != 0 ||
        d.size != DMA_BUFFER_BYTES ||
        d.length != DMA_BUFFER_BYTES ||
        d.owner != 1 ||
        d.qe.stqe_next !=
            &dmaDescSlots[(i + 1) % DMA_BUFFER_COUNT].desc) {
      Serial.printf("DMA descriptor validation failed: %lu\n",
                    (unsigned long)i);
      return false;
    }
  }

  return true;
}

static void attachLcdPinsMonoLeft() {
  gpio_set_direction((gpio_num_t)LCD_WR_PIN, GPIO_MODE_OUTPUT);
  gpio_set_direction((gpio_num_t)LCD_LEFT_PIN, GPIO_MODE_OUTPUT);

  esp_rom_gpio_connect_out_signal(LCD_WR_PIN, I2S0O_WS_OUT_IDX, true, false);
  esp_rom_gpio_connect_out_signal(LCD_LEFT_PIN, I2S0O_DATA_OUT23_IDX, false, false);
}

static bool initI2S0LcdDma() {
  if (!allocateDmaRing()) {
    setError("DMA alloc/validate failed");
    return false;
  }

  bool endedDuringPrefill = false;
  for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
    if (fillDmaBuffer(i)) {
      endedDuringPrefill = true;
      for (uint32_t j = i + 1; j < DMA_BUFFER_COUNT; ++j) {
        memset(dmaBuffers + j * DMA_BUFFER_BYTES, 0, DMA_BUFFER_BYTES);
      }
      break;
    }
  }
  if (endedDuringPrefill) {
    finalBufferIndex = DMA_BUFFER_COUNT - 1;
  }

  periph_module_reset(PERIPH_I2S0_MODULE);
  periph_module_enable(PERIPH_I2S0_MODULE);
  attachLcdPinsMonoLeft();

  I2S0.conf.tx_start = 0;
  I2S0.conf.tx_reset = 1;
  I2S0.conf.tx_fifo_reset = 1;
  I2S0.lc_conf.out_rst = 1;
  I2S0.lc_conf.ahbm_fifo_rst = 1;
  esp_rom_delay_us(2);
  I2S0.conf.tx_reset = 0;
  I2S0.conf.tx_fifo_reset = 0;
  I2S0.lc_conf.out_rst = 0;
  I2S0.lc_conf.ahbm_fifo_rst = 0;

  I2S0.conf.tx_slave_mod = 0;
  I2S0.conf.tx_right_first = 0;
  I2S0.conf.tx_mono = 0;
  I2S0.conf.tx_msb_shift = 0;

  I2S0.conf2.lcd_en = 1;
  I2S0.conf2.camera_en = 0;
  I2S0.conf2.lcd_tx_wrx2_en = 1;
  I2S0.conf2.lcd_tx_sdx2_en = 0;

  I2S0.fifo_conf.dscr_en = 1;
  I2S0.fifo_conf.tx_fifo_mod = 1;
  I2S0.fifo_conf.tx_fifo_mod_force_en = 1;
  I2S0.fifo_conf.tx_data_num = 32;
  I2S0.conf_chan.tx_chan_mod = 0;

  I2S0.sample_rate_conf.tx_bits_mod = 8;
  I2S0.sample_rate_conf.tx_bck_div_num = 2;

  I2S0.clkm_conf.clka_en = 0;
  I2S0.clkm_conf.clk_en = 1;
  if (inputRate == 44100) {
    I2S0.clkm_conf.clkm_div_num = 7;
    I2S0.clkm_conf.clkm_div_b = 5;
    I2S0.clkm_conf.clkm_div_a = 58;
  } else {
    I2S0.clkm_conf.clkm_div_num = 6;
    I2S0.clkm_conf.clkm_div_b = 25;
    I2S0.clkm_conf.clkm_div_a = 49;
  }

  I2S0.conf1.tx_stop_en = 1;

  // DMA burst mode:
  // - Descriptor slots are 16-byte aligned and 16 bytes apart.
  // - DMA data buffers are 16-byte aligned.
  // - Each buffer length is 3968 bytes (multiple of 16).
  I2S0.lc_conf.outdscr_burst_en = 1;
  I2S0.lc_conf.out_data_burst_en = 1;

  // Keep hardware owner checking disabled for this test.
  I2S0.lc_conf.check_owner = 0;

  I2S0.int_ena.val = 0;
  I2S0.int_clr.val = 0xFFFFFFFF;
  I2S0.int_ena.out_eof = 1;
  I2S0.int_ena.out_dscr_err = 1;

  if (esp_intr_alloc(ETS_I2S0_INTR_SOURCE,
                     ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL1,
                     i2sDmaIsr, nullptr, &i2sInterruptHandle) != ESP_OK) {
    setError("I2S0 ISR alloc failed");
    return false;
  }

  // 启动前寄存器记录
  appendLog("DMA PRESTART:");
  appendLog("desc_base=0x%08lX",
            (unsigned long)(uintptr_t)&dmaDescSlots[0].desc);
  appendLog("buf_base=0x%08lX",
            (unsigned long)(uintptr_t)dmaBuffers);
  appendLog("lc_conf=0x%08lX",
            (unsigned long)I2S0.lc_conf.val);
  appendLog("fifo_conf=0x%08lX",
            (unsigned long)I2S0.fifo_conf.val);
  appendLog("out_link_before=0x%08lX",
            (unsigned long)I2S0.out_link.val);

  I2S0.out_link.addr = ((uint32_t)&dmaDescSlots[0].desc) >> 4;
  I2S0.out_link.stop = 0;
  I2S0.out_link.start = 1;
  I2S0.conf.tx_start = 1;
  dmaStarted = true;
  return true;
}

static void serviceDmaProducer() {
  if (!dmaStarted || playbackFinished) return;

  uint32_t freeMask = 0;
  portENTER_CRITICAL(&dmaMux);
  freeMask = dmaFreeMask;
  portEXIT_CRITICAL(&dmaMux);

  if (freeMask == 0) return;

  for (uint32_t i = 0; i < DMA_BUFFER_COUNT; ++i) {
    const uint32_t bit = (1UL << i);
    if (freeMask & bit) {
      portENTER_CRITICAL(&dmaMux);
      dmaFreeMask &= ~bit;
      portEXIT_CRITICAL(&dmaMux);

      const bool thisIsFinal = fillDmaBuffer(i);
      producerRefillCount++;
      if (thisIsFinal && finalBufferIndex < 0) {
        finalBufferIndex = (int32_t)i;
      }
      return;
    }
  }
}

static void stopPlaybackAndFinalize() {
  I2S0.conf.tx_start = 0;
  I2S0.out_link.stop = 1;
  dmaStarted = false;

  if (i2sInterruptHandle) {
    esp_intr_free(i2sInterruptHandle);
    i2sInterruptHandle = nullptr;
  }
  if (wavFile) wavFile.close();

  if (dmaErrorCount > 0 || dmaUnknownDescCount > 0) {
    snprintf(lastErrorMsg, sizeof(lastErrorMsg), "DMA err=%lu unk=%lu",
             (unsigned long)dmaErrorCount, (unsigned long)dmaUnknownDescCount);
    uiState = UI_ERROR;
  } else {
    uiState = UI_FINISH;
  }

  const bool sdOk = writeFullLogToSd();
  tftDrawStatus();
  dumpLogToSerial(sdOk);
}

void setup() {
  tftInit();
  tftDrawHeader();
  uiState = UI_INITIAL;
  appendLog("state=initial");
  tftDrawStatus();

  pinMode(AMP_EN_PIN, OUTPUT);
  digitalWrite(AMP_EN_PIN, HIGH);

  if (!initSD()) {
    setError("SD mount failed");
    dumpLogToSerial(false);
    return;
  }
  appendLog("SD mounted");

  wavFile = SD.open("/test.wav", FILE_READ);
  if (!wavFile) {
    setError("missing /test.wav");
    const bool ok = writeFullLogToSd();
    dumpLogToSerial(ok);
    return;
  }

  if (!parseWavHeader(wavFile)) {
    wavFile.close();
    setError("invalid WAV header");
    const bool ok = writeFullLogToSd();
    dumpLogToSerial(ok);
    return;
  }
  appendLog("WAV %luHz %uch %ubit %luB", (unsigned long)inputRate,
            inputChannels, inputBits, (unsigned long)dataChunkSize);

  outputRate = inputRate * DSP_UPSAMPLE;
  audioDSP = new SFFAudioDSP((double)inputRate);
  if (!audioDSP) {
    setError("DSP alloc failed");
    const bool ok = writeFullLogToSd();
    dumpLogToSerial(ok);
    return;
  }
  audioDSP->setMode(ApodizingPreFIR::NATURAL_AIR);

  if (!initI2S0LcdDma()) {
    const bool ok = writeFullLogToSd();
    dumpLogToSerial(ok);
    return;
  }

  playbackStartMs = millis();
  uiState = UI_PLAYING;
  appendLog("state=playing (30s limit)");
  tftDrawStatus();
}

void loop() {
  if (!dmaStarted) {
    delay(100);
    return;
  }

  if (!stoppedByTimeout && (millis() - playbackStartMs >= MAX_PLAYBACK_MS)) {
    stoppedByTimeout = true;
    playbackFinished = true;
    appendLog("auto-stop after 30s");
  }

  if (playbackFinished) {
    stopPlaybackAndFinalize();
    while (true) delay(1000);
  }

  serviceDmaProducer();

  static uint32_t lastUiMs = 0;
  const uint32_t now = millis();
  if (now - lastUiMs >= 1000) {
    lastUiMs = now;
    tftDrawStatus();
  }

  taskYIELD();
}
