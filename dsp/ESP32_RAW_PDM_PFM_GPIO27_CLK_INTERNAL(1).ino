/*
 * SFF-FMDAC ESP32 - I2S0 RAW PDM TX carrying the existing 1-bit PFM stream
 * Target: classic ESP32-WROOM-32E, Arduino-ESP32 Core 3.3.5 / ESP-IDF 5.5.x
 *
 * GPIO routing:
 *   GPIO27 : PDM DOUT, one continuous mono RAW PFM bitstream
 *   PDM CLK: generated internally, GPIO routing disabled (I2S_GPIO_UNUSED)
 *   GPIO01 : unused; no BCLK/WS/UART output during playback
 *
 * RAW PDM is used as a DMA serializer only. The PCM-to-PDM converter is
 * explicitly disabled; SFFAudioDSP and the existing PFM phase accumulator
 * remain unchanged. The raw PDM DMA buffer is 16-bit units, with each
 * original 32-bit PFM word split high-half first then low-half (MSB-first).
 *
 * 44.1k input -> DSP 176.4k -> 32 PFM ticks/DSP frame = 5.6448 MHz
 * 48.0k input -> DSP 192.0k -> 32 PFM ticks/DSP frame = 6.1440 MHz
 *
 * NOTE: GPIO clock output is intentionally not routed. The I2S PDM engine
 * still requires and internally generates its sampling clock for DMA TX.
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include <math.h>
#include <string.h>
#include <stdarg.h>

#include "SFFAudioDSP.h"
#include "driver/i2s_pdm.h"
#include "driver/gpio.h"
#include "esp_err.h"

// ---------------- GPIO / storage ----------------
#define SD_CS_PIN       5
#define SD_SCK_PIN      18
#define SD_MISO_PIN     19
#define SD_MOSI_PIN     23
#define AMP_EN_PIN      4
#define PFM_DATA_PIN    27

#define LOG_FILE_PATH   "/i2s_pfm_mono_log.txt"
static constexpr uint32_t MAX_PLAYBACK_MS = 30000UL;

// ---------------- PFM / block sizing ----------------
static constexpr uint32_t DSP_UPSAMPLE = 4;
static constexpr uint32_t PFM_TICKS_PER_DSP_FRAME = 32;
static constexpr uint32_t INPUT_FRAMES_PER_BLOCK = 31;
static constexpr uint32_t WORDS_PER_INPUT_FRAME = DSP_UPSAMPLE;
static constexpr uint32_t TX_WORDS_PER_BLOCK =
    INPUT_FRAMES_PER_BLOCK * WORDS_PER_INPUT_FRAME; // 124 x 32-bit
static constexpr size_t TX_BYTES_PER_BLOCK = TX_WORDS_PER_BLOCK * sizeof(uint32_t);
static_assert(TX_WORDS_PER_BLOCK == 124, "Unexpected I2S block size");

// Eight DMA descriptors, 128 I2S stereo frames per descriptor.
// One descriptor = 128 * 2 slots * 4 bytes = 1024 bytes.
static constexpr uint32_t I2S_DMA_DESC_NUM = 8;
static constexpr uint32_t I2S_DMA_FRAME_NUM = 128;

// ---------------- UI / state ----------------
enum UiState : uint8_t { UI_INITIAL, UI_PLAYING, UI_FINISH, UI_ERROR };
static TFT_eSPI tft;
static UiState uiState = UI_INITIAL;
static char lastErrorMsg[128] = {0};
static bool sdMounted = false;
static bool stoppedByTimeout = false;
static bool playbackFinished = false;
static uint32_t playbackStartMs = 0;
static uint32_t lastUiMs = 0;

// ---------------- RAM log ----------------
static char logBuffer[4096];
static size_t logUsed = 0;
static void appendLog(const char *fmt, ...) {
  char line[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  char stamped[288];
  int n = snprintf(stamped, sizeof(stamped), "[%lu ms] %s\n",
                   (unsigned long)millis(), line);
  if (n <= 0) return;
  size_t len = (size_t)n;
  if (len >= sizeof(logBuffer)) len = sizeof(logBuffer) - 1;
  if (logUsed + len >= sizeof(logBuffer)) {
    size_t drop = logUsed + len - (sizeof(logBuffer) - 1) + 256;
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

// ---------------- WAV / DSP / I2S state ----------------
static File wavFile;
static SFFAudioDSP *audioDSP = nullptr;
static i2s_chan_handle_t txHandle = nullptr;
static bool i2sEnabled = false;

static uint32_t inputRate = 0;
static uint32_t pdmBitRate = 0;
static uint16_t inputBits = 16;
static uint16_t inputChannels = 2;
static uint32_t dataChunkSize = 0;
static uint32_t wavDataBytesRead = 0;
static bool wavExhausted = false;

static uint64_t inputFramesProcessed = 0;
static uint64_t dspFramesGenerated = 0;
static uint64_t pfmTicksGenerated = 0;
static uint64_t pdmBytesSubmitted = 0;
static uint32_t txBlockCount = 0;
static uint32_t pdmWriteErrors = 0;
static uint32_t pdmShortWrites = 0;
static uint32_t maxWriteMs = 0;
static uint32_t lastWriteMs = 0;
static uint32_t outputRate = 0;
static uint32_t pfmPhaseL = 0;

// ---------------- UI ----------------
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
  tft.drawString("RAW PDM PFM TX", 10, 8);
  tft.setTextSize(1);
  tft.drawLine(0, 34, 320, 34, TFT_WHITE);
}
static void tftDrawStatus() {
  tft.fillRect(0, 40, 320, 200, TFT_BLACK);
  tft.setTextSize(2);
  if (uiState == UI_INITIAL) {
    tft.setTextColor(TFT_YELLOW, TFT_BLACK); tft.drawString("State: initial", 10, 48);
  } else if (uiState == UI_PLAYING) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK); tft.drawString("State: playing", 10, 48);
  } else if (uiState == UI_FINISH) {
    tft.setTextColor(TFT_CYAN, TFT_BLACK); tft.drawString("State: finish", 10, 48);
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK); tft.drawString("State: ERROR", 10, 48);
  }
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("DATA=IO27  CLK internal  IO01 unused", 10, 82);
  tft.drawString("WAV: " + String((unsigned long)wavDataBytesRead) + "/" +
                 String((unsigned long)dataChunkSize), 10, 104);
  tft.drawString("Rate: " + String((unsigned long)inputRate) + " -> " +
                 String((unsigned long)outputRate), 10, 124);
  tft.drawString("RAW PDM bit rate: " + String((unsigned long)pdmBitRate), 10, 144);
  tft.drawString("Blocks: " + String((unsigned long)txBlockCount) +
                 "  WriteErr: " + String((unsigned long)pdmWriteErrors), 10, 164);
  if (uiState == UI_ERROR && lastErrorMsg[0]) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString(String("ERR: ") + lastErrorMsg, 10, 194);
  } else if (uiState == UI_FINISH) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString(stoppedByTimeout ? "Stopped at 30s" : "WAV finished", 10, 194);
  }
}
static void setError(const char *msg) {
  snprintf(lastErrorMsg, sizeof(lastErrorMsg), "%s", msg);
  uiState = UI_ERROR;
  appendLog("ERROR: %s", msg);
  tftDrawStatus();
}

// ---------------- WAV helpers ----------------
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
static bool parseWavHeader(File &f) {
  uint8_t h[44];
  if (f.read(h, sizeof(h)) != sizeof(h)) return false;
  if (memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4) ||
      memcmp(h + 12, "fmt ", 4) || memcmp(h + 36, "data", 4)) return false;
  uint16_t format = readLE16(h + 20);
  inputChannels = readLE16(h + 22);
  inputRate = readLE32(h + 24);
  inputBits = readLE16(h + 34);
  dataChunkSize = readLE32(h + 40);
  if (format != 1 || (inputChannels != 1 && inputChannels != 2) ||
      (inputBits != 16 && inputBits != 24) ||
      (inputRate != 44100 && inputRate != 48000)) return false;
  return true;
}
static bool initSD() {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN, SPI, 20000000)) { sdMounted = false; return false; }
  sdMounted = true;
  return true;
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
static inline uint8_t nextPfmBit(uint32_t inc) {
  const uint32_t oldPhase = pfmPhaseL;
  pfmPhaseL += inc;
  return (pfmPhaseL < oldPhase) ? 1 : 0;
}

// Fill 248 16-bit RAW PDM units. Each original PFM word contains 32
// consecutive bits MSB-first; split it into high 16 bits then low 16 bits.
// This preserves the original continuous PFM bit sequence in the RAW buffer.
static bool fillPdmBlock(uint16_t *dst) {
  const uint32_t bytesPerSample = inputBits / 8;
  const uint32_t bytesPerFrame = bytesPerSample * inputChannels;
  uint8_t raw[INPUT_FRAMES_PER_BLOCK * 6] = {0};
  uint32_t framesRead = 0;

  if (!wavExhausted) {
    uint32_t remaining = dataChunkSize - wavDataBytesRead;
    uint32_t want = INPUT_FRAMES_PER_BLOCK * bytesPerFrame;
    if (want > remaining) want = remaining;
    if (want > 0) {
      size_t got = wavFile.read(raw, want);
      wavDataBytesRead += (uint32_t)got;
      framesRead = (uint32_t)got / bytesPerFrame;
      if (got != want || framesRead < INPUT_FRAMES_PER_BLOCK ||
          wavDataBytesRead >= dataChunkSize) wavExhausted = true;
    } else {
      wavExhausted = true;
    }
  }

  uint32_t outWord = 0;
  for (uint32_t frame = 0; frame < INPUT_FRAMES_PER_BLOCK; ++frame) {
    float inL = 0.0f, inR = 0.0f;
    if (frame < framesRead) {
      const uint8_t *p = raw + frame * bytesPerFrame;
      if (inputBits == 16) {
        inL = (float)(int16_t)readLE16(p) / 32768.0f;
        inR = (inputChannels == 2) ?
              (float)(int16_t)readLE16(p + 2) / 32768.0f : inL;
      } else {
        inL = (float)decodeS24LE(p) / 8388608.0f;
        inR = (inputChannels == 2) ?
              (float)decodeS24LE(p + 3) / 8388608.0f : inL;
      }
      inputFramesProcessed++;
    }

    float outL4[4], outR4[4];
    audioDSP->process1xTo4x(inL, inR, outL4, outR4);
    for (uint32_t k = 0; k < DSP_UPSAMPLE; ++k) {
      const uint32_t incL = audioToPfmIncrement(outL4[k]);
      uint32_t packed = 0;
      for (uint32_t t = 0; t < PFM_TICKS_PER_DSP_FRAME; ++t) {
        packed = (packed << 1) | nextPfmBit(incL);
      }
      dst[outWord++] = (uint16_t)(packed >> 16);
      dst[outWord++] = (uint16_t)(packed & 0xFFFFU);
      dspFramesGenerated++;
      pfmTicksGenerated += PFM_TICKS_PER_DSP_FRAME;
    }
  }
  return wavExhausted;
}

// ---------------- RAW PDM TX ----------------
static bool initPdmTx() {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = I2S_DMA_DESC_NUM;
  chanCfg.dma_frame_num = I2S_DMA_FRAME_NUM;
  chanCfg.auto_clear = true;

  esp_err_t err = i2s_new_channel(&chanCfg, &txHandle, nullptr);
  if (err != ESP_OK) {
    appendLog("i2s_new_channel failed: %s", esp_err_to_name(err));
    return false;
  }

  i2s_pdm_tx_config_t pdmCfg = {};
  pdmCfg.clk_cfg.sample_rate_hz = pdmBitRate;
  pdmCfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
  pdmCfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  // RAW mode: no PCM-to-PDM interpolation/filter is requested.
  pdmCfg.clk_cfg.up_sample_fp = 0;
  pdmCfg.clk_cfg.up_sample_fs = 0;
  pdmCfg.clk_cfg.bclk_div = 8;

  pdmCfg.slot_cfg = I2S_PDM_TX_SLOT_RAW_FMT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.slot_cfg.data_fmt = I2S_PDM_DATA_FMT_RAW;

  pdmCfg.gpio_cfg.clk = I2S_GPIO_UNUSED;  // Keep the PDM clock internal
  pdmCfg.gpio_cfg.dout = (gpio_num_t)PFM_DATA_PIN;
  pdmCfg.gpio_cfg.invert_flags.clk_inv = false;

  err = i2s_channel_init_pdm_tx_mode(txHandle, &pdmCfg);
  if (err != ESP_OK) {
    appendLog("i2s_channel_init_pdm_tx_mode failed: %s", esp_err_to_name(err));
    i2s_del_channel(txHandle); txHandle = nullptr;
    return false;
  }

  err = i2s_channel_enable(txHandle);
  if (err != ESP_OK) {
    appendLog("i2s_channel_enable failed: %s", esp_err_to_name(err));
    i2s_del_channel(txHandle); txHandle = nullptr;
    return false;
  }

  i2sEnabled = true;
  appendLog("I2S0 RAW PDM TX enabled: DATA=GPIO%d CLK=internal rate=%luHz mono 16bit RAW APLL",
            PFM_DATA_PIN, (unsigned long)pdmBitRate);
  return true;
}

static bool writePdmBlock(const uint16_t *words) {
  const uint8_t *src = (const uint8_t *)words;
  size_t remaining = TX_BYTES_PER_BLOCK;
  const uint32_t t0 = millis();
  while (remaining > 0) {
    size_t written = 0;
    esp_err_t err = i2s_channel_write(txHandle, src, remaining,
                                     &written, pdMS_TO_TICKS(1000));
    if (err != ESP_OK || written == 0) {
      pdmWriteErrors++;
      appendLog("RAW PDM write failed err=%s written=%u remaining=%u",
                esp_err_to_name(err), (unsigned)written, (unsigned)remaining);
      return false;
    }
    if (written < remaining) pdmShortWrites++;
    src += written;
    remaining -= written;
    pdmBytesSubmitted += written;
  }
  lastWriteMs = millis() - t0;
  if (lastWriteMs > maxWriteMs) maxWriteMs = lastWriteMs;
  txBlockCount++;
  return true;
}

static bool writeLogToSd() {
  if (!sdMounted) return false;
  SD.remove(LOG_FILE_PATH);
  File f = SD.open(LOG_FILE_PATH, FILE_WRITE);
  if (!f) return false;
  const uint32_t elapsed = playbackStartMs ? millis() - playbackStartMs : 0;
  f.println("=== ESP32 I2S0 RAW PDM PFM Mono Stream ===");
  f.printf("State: %s\n", uiState == UI_FINISH ? "finish" : "error");
  f.printf("Stop: %s\n", stoppedByTimeout ? "30s timeout" : "WAV EOF/error");
  f.printf("Elapsed ms: %lu\n", (unsigned long)elapsed);
  f.printf("Last error: %s\n", lastErrorMsg[0] ? lastErrorMsg : "none");
  f.printf("WAV: %lu Hz, %u ch, %u bit, bytes=%lu/%lu\n",
           (unsigned long)inputRate, inputChannels, inputBits,
           (unsigned long)wavDataBytesRead, (unsigned long)dataChunkSize);
  f.printf("DSP frames: %llu\n", (unsigned long long)dspFramesGenerated);
  f.printf("PFM ticks: %llu\n", (unsigned long long)pfmTicksGenerated);
  f.printf("RAW PDM bit rate: %lu Hz\n", (unsigned long)pdmBitRate);
  f.println("PDM CLK GPIO: unused (internal clock only)");
  f.printf("TX blocks: %lu, bytes submitted: %llu\n",
           (unsigned long)txBlockCount, (unsigned long long)pdmBytesSubmitted);
  f.printf("RAW PDM write errors: %lu, short writes: %lu\n",
           (unsigned long)pdmWriteErrors, (unsigned long)pdmShortWrites);
  f.printf("Last/max write ms: %lu/%lu\n",
           (unsigned long)lastWriteMs, (unsigned long)maxWriteMs);
  f.println("--- Trace ---");
  f.write((const uint8_t *)logBuffer, logUsed);
  f.flush(); f.close();
  return true;
}

static void dumpLogToSerial(bool sdOk) {
  // I2S has been disabled before restoring UART0 TX on GPIO1.
  if (txHandle) {
    if (i2sEnabled) { i2s_channel_disable(txHandle); i2sEnabled = false; }
    i2s_del_channel(txHandle); txHandle = nullptr;
  }
  Serial.begin(115200);
  delay(150);
  Serial.println();
  Serial.println("========== BEGIN RAW PDM PFM LOG ==========");
  if (sdOk) {
    File f = SD.open(LOG_FILE_PATH, FILE_READ);
    if (f) {
      uint8_t b[256];
      while (f.available()) { size_t n = f.read(b, sizeof(b)); if (!n) break; Serial.write(b, n); }
      f.close();
    } else {
      Serial.write((const uint8_t *)logBuffer, logUsed);
    }
  } else {
    Serial.write((const uint8_t *)logBuffer, logUsed);
  }
  Serial.println();
  Serial.println("=========== END RAW PDM PFM LOG ===========");
  Serial.flush();
}

static void finishPlayback() {
  if (txHandle && i2sEnabled) {
    i2s_channel_disable(txHandle);
    i2sEnabled = false;
  }
  if (wavFile) wavFile.close();
  uiState = (pdmWriteErrors == 0) ? UI_FINISH : UI_ERROR;
  const bool sdOk = writeLogToSd();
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
  digitalWrite(AMP_EN_PIN, HIGH); // disable amplifier during electrical test

  if (!initSD()) { setError("SD mount failed"); dumpLogToSerial(false); return; }
  appendLog("SD mounted");

  wavFile = SD.open("/test.wav", FILE_READ);
  if (!wavFile) { setError("missing /test.wav"); bool ok = writeLogToSd(); dumpLogToSerial(ok); return; }
  if (!parseWavHeader(wavFile)) {
    wavFile.close(); setError("unsupported WAV (PCM 44.1/48k, 16/24bit)");
    bool ok = writeLogToSd(); dumpLogToSerial(ok); return;
  }

  outputRate = inputRate * DSP_UPSAMPLE;
  // RAW PDM sample_rate_hz is set to the actual PFM bit clock.
  pdmBitRate = outputRate * PFM_TICKS_PER_DSP_FRAME;
  audioDSP = new SFFAudioDSP((double)inputRate);
  if (!audioDSP) { setError("DSP alloc failed"); bool ok = writeLogToSd(); dumpLogToSerial(ok); return; }
  audioDSP->setMode(ApodizingPreFIR::NATURAL_AIR);

  appendLog("WAV %luHz %uch %ubit data=%lu bytes",
            (unsigned long)inputRate, inputChannels, inputBits,
            (unsigned long)dataChunkSize);
  appendLog("DSP output=%luHz PFM ticks/frame=%lu RAW PDM rate=%luHz",
            (unsigned long)outputRate, (unsigned long)PFM_TICKS_PER_DSP_FRAME,
            (unsigned long)pdmBitRate);

  if (!initPdmTx()) {
    setError("I2S0 RAW PDM TX initialization failed (see trace log)");
    bool ok = writeLogToSd(); dumpLogToSerial(ok); return;
  }

  playbackStartMs = millis();
  uiState = UI_PLAYING;
  appendLog("state=playing 30s limit");
  tftDrawStatus();
}

void loop() {
  if (!i2sEnabled || playbackFinished) { delay(50); return; }

  if (!stoppedByTimeout && millis() - playbackStartMs >= MAX_PLAYBACK_MS) {
    stoppedByTimeout = true;
    playbackFinished = true;
    appendLog("auto-stop at 30 seconds");
  }
  if (playbackFinished) { finishPlayback(); while (true) delay(1000); }

  // 124 original 32-bit PFM words become 248 x 16-bit RAW PDM units.
  // Total remains 496 bytes = 3968 consecutive PFM bits.
  uint16_t txWords[TX_WORDS_PER_BLOCK * 2];
  const bool finalBlock = fillPdmBlock(txWords);
  if (!writePdmBlock(txWords)) {
    playbackFinished = true;
    setError("RAW PDM write failed/timeout");
  } else if (finalBlock) {
    playbackFinished = true;
    appendLog("WAV EOF reached after final padded block");
  }

  const uint32_t now = millis();
  if (now - lastUiMs >= 1000) {
    lastUiMs = now;
    tftDrawStatus();
  }
}
