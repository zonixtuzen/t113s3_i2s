#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <ESP_I2S.h>
#include <TFT_eSPI.h>
#include "SFFAudioDSP.h"

// ============================================================
// SFF-FMDAC ESP32 AutoTest - buffered streaming revision
// Board: Keyes 62520093 / 62520094, ESP32-WROOM-32E
// Arduino-ESP32 Core: 3.3.5
//
// Preserved:
//   - SFFAudioDSP + ApodizingPreFIR::NATURAL_AIR
//   - 44.1 kHz WAV input -> 176.4 kHz, 16-bit stereo I2S
//   - GPIO1 DOUT -> GPIO35 DIN physical loopback
//   - TFT status display and TX/RX RAW dumps
//
// Architecture:
//   SD WAV reader task -> WAV block queue -> DSP/I2S TX task
//   I2S RX task -> dump queue -> buffered SD writer task
//
// Note:
//   ESP_I2S already uses ESP-IDF DMA internally. This sketch uses
//   block buffering and task separation; it does not replace the
//   core's I2S DMA driver.
// ============================================================

// ---------------- GPIO ----------------
#define SD_CS_PIN       5
#define SD_SCK_PIN      18
#define SD_MISO_PIN     19
#define SD_MOSI_PIN     23
#define AMP_EN_PIN      4

#define I2S_BCLK_PIN    27
#define I2S_WS_PIN      22
#define I2S_DOUT_PIN    1
#define I2S_DIN_PIN     35

// ---------------- Audio / buffers ----------------
static constexpr uint32_t I2S_RATE_MULTIPLIER = 4;
static constexpr uint32_t I2S_RATE_INPUT_ONLY = 44100;
static constexpr uint32_t I2S_RATE_OUTPUT_ONLY =
    I2S_RATE_INPUT_ONLY * I2S_RATE_MULTIPLIER;

static constexpr uint32_t TX_FRAMES_PER_BLOCK = 128;
static constexpr size_t BYTES_PER_FRAME = 4;  // 16-bit L + 16-bit R
static constexpr size_t TX_BLOCK_BYTES =
    TX_FRAMES_PER_BLOCK * BYTES_PER_FRAME;

static constexpr uint32_t WAV_FRAMES_PER_BLOCK = 256;
static constexpr size_t WAV_MAX_BYTES_PER_FRAME = 6; // 24-bit stereo
static constexpr size_t WAV_BLOCK_BYTES =
    WAV_FRAMES_PER_BLOCK * WAV_MAX_BYTES_PER_FRAME;

static constexpr UBaseType_t WAV_QUEUE_DEPTH = 4;
static constexpr UBaseType_t DUMP_QUEUE_DEPTH = 96;
static constexpr size_t SD_ACCUM_BYTES = 4096;
static constexpr uint32_t SD_SPI_HZ = 20000000;

static_assert(TX_BLOCK_BYTES <= 65535, "TX block too large");
static_assert(WAV_BLOCK_BYTES <= 65535, "WAV block too large");

// ---------------- State ----------------
enum TestStage : uint8_t {
  STAGE_IDLE,
  STAGE_SCANNING,
  STAGE_INIT,
  STAGE_RUNNING,
  STAGE_FINISHING,
  STAGE_DONE_ALL,
  STAGE_ERROR
};

enum DumpKind : uint8_t {
  DUMP_TX = 1,
  DUMP_RX = 2
};

struct DumpPacket {
  uint8_t kind;
  uint16_t length;
  uint8_t data[TX_BLOCK_BYTES];
};

struct WavBlock {
  uint16_t length;
  uint8_t eof;
  uint8_t data[WAV_BLOCK_BYTES];
};

// ---------------- Objects ----------------
TFT_eSPI tft;
I2SClass I2S;

File wavFile;
File txDumpFile;
File rxDumpFile;
File logFile;   // 诊断日志文件 /test_log.txt

SFFAudioDSP *audioDSP = nullptr;

QueueHandle_t wavQueue = nullptr;
QueueHandle_t dumpQueue = nullptr;
SemaphoreHandle_t sdMutex = nullptr;

TaskHandle_t wavReaderTaskHandle = nullptr;
TaskHandle_t playbackTaskHandle = nullptr;
TaskHandle_t rxTaskHandle = nullptr;
TaskHandle_t sdTaskHandle = nullptr;

volatile bool playbackRunning = false;
volatile bool captureRunning = false;
volatile bool writerRunning = false;
volatile bool testActive = false;
volatile bool playbackFailed = false;
volatile bool wavReadFailed = false;
volatile bool sdWriterFailed = false;
volatile bool dumpOverflow = false;
volatile TestStage currentStage = STAGE_IDLE;

// ---------------- File list ----------------
#define MAX_TEST_FILES 64
char testFiles[MAX_TEST_FILES][64];
int testFileCount = 0;
int testFileIndex = -1;

// ---------------- WAV metadata ----------------
uint32_t inputRate = 0;
uint32_t outputRate = 0;
uint16_t inputBits = 16;
uint16_t inputChannels = 2;
uint16_t inputBlockAlign = 4;
uint32_t dataChunkSize = 0;
volatile uint32_t wavDataBytesRead = 0;

// ---------------- Statistics ----------------
volatile uint32_t rxBlocks = 0;
volatile uint32_t rxShortBlocks = 0;
volatile uint32_t rxReadErrors = 0;
volatile uint32_t rxQueueDrops = 0;
volatile uint32_t txQueueDrops = 0;
volatile uint32_t txWriteErrors = 0;
volatile uint32_t sdWriteErrors = 0;
volatile uint32_t txBytesQueued = 0;
volatile uint32_t rxBytesQueued = 0;
volatile uint32_t txBytesSaved = 0;
volatile uint32_t rxBytesSaved = 0;
volatile uint32_t totalFramesPushed = 0;
volatile uint32_t wavReadBlocks = 0;
volatile uint32_t wavReadErrors = 0;

// TX实际写入I2S驱动的数据量，不等于DSP生成量
volatile uint32_t txAcceptedBytes = 0;

// I2S.write()诊断
volatile uint32_t i2sWriteCalls = 0;
volatile uint32_t i2sWriteZeroReturns = 0;
volatile uint32_t i2sWriteMaxZeroStreak = 0;
volatile uint32_t i2sWriteTimeouts = 0;
volatile uint32_t i2sWriteUnalignedReturns = 0;

// RX实际读取量
volatile uint32_t rxCapturedBytes = 0;

// TX/RX同步状态
volatile bool txHasStarted = false;
volatile bool txHasFinished = false;

volatile uint32_t rxStartBytes = 0;
volatile uint32_t rxTargetBytes = 0;

// RX额外保留约4ms尾部数据
static constexpr uint32_t RX_TAIL_BYTES = 2048;

// I2S连续无进展的超时阈值
static constexpr uint32_t I2S_WRITE_STALL_TIMEOUT_MS = 3000;

uint32_t testStartMs = 0;
uint32_t testEndMs = 0;
uint32_t lastTftUpdate = 0;

// ---------------- Working buffers ----------------
static int16_t txBlock[TX_FRAMES_PER_BLOCK * 2];
static size_t txFramesUsed = 0;

// Writer accumulators live in static RAM, not task stacks.
static uint8_t txSdAccum[SD_ACCUM_BYTES];
static uint8_t rxSdAccum[SD_ACCUM_BYTES];

// ============================================================
// TFT
// ============================================================
void tftInit() {
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
}

void tftDrawHeader() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(2);
  tft.drawString("SFF-FMDAC AutoTest", 10, 8);
  tft.setTextSize(1);
  tft.drawLine(0, 34, 320, 34, TFT_WHITE);
}

void tftDrawStatus() {
  tft.fillRect(0, 40, 320, 200, TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);

  if (testFileIndex >= 0 && testFileIndex < testFileCount) {
    String name = String(testFiles[testFileIndex]);
    if (name.length() > 30) name = name.substring(0, 27) + "...";
    tft.drawString("File: " + name, 8, 44);
  } else {
    tft.drawString("File: --", 8, 44);
  }

  tft.drawString("Rate: " + String(inputRate) + " -> " +
                 String(outputRate) + " Hz", 8, 66);
  tft.drawString("Test: " + String(testFileIndex + 1) + "/" +
                 String(testFileCount), 8, 88);

  if (currentStage == STAGE_RUNNING) {
    int step = testFileIndex + 1;
    if (step > 6) step = 6;
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("Progress: " + String(step) + " / 6", 8, 110);
  } else {
    tft.drawString("Progress: -- / 6", 8, 110);
  }

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("TX: " + String((unsigned long)totalFramesPushed) +
                 " frames", 8, 132);
  tft.drawString("RX: " + String((unsigned long)rxBlocks) +
                 " blocks, short " + String((unsigned long)rxShortBlocks),
                 8, 154);

  switch (currentStage) {
    case STAGE_SCANNING:
    case STAGE_INIT:
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      tft.drawString("Starting...", 8, 176);
      break;
    case STAGE_RUNNING:
      tft.setTextColor(TFT_GREEN, TFT_BLACK);
      tft.drawString("Running...", 8, 176);
      break;
    case STAGE_FINISHING:
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      tft.drawString("Finishing...", 8, 176);
      break;
    case STAGE_DONE_ALL:
      tft.setTextColor(TFT_GREEN, TFT_BLACK);
      tft.drawString("Finish", 8, 176);
      break;
    case STAGE_ERROR:
      tft.setTextColor(TFT_RED, TFT_BLACK);
      tft.drawString("ERROR", 8, 176);
      break;
    default:
      tft.drawString("Idle", 8, 176);
      break;
  }

  if (currentStage == STAGE_DONE_ALL) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("Finished.", 8, 210);
  } else if (currentStage == STAGE_ERROR) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("Failed - inspect serial/stats", 8, 210);
  } else {
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(" ", 8, 210);
  }
}

// ============================================================
// WAV helpers
// ============================================================
static uint16_t readLE16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t readLE32(const uint8_t *p) {
  return (uint32_t)p[0] |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static int32_t decodeS24LE(const uint8_t *p) {
  int32_t v = (int32_t)((uint32_t)p[0] |
             ((uint32_t)p[1] << 8) |
             ((uint32_t)p[2] << 16));
  if (v & 0x00800000) v |= (int32_t)0xFF000000;
  return v;
}

static int16_t floatToS16(float x) {
  if (x >= 1.0f) x = 0.999969482f;
  if (x < -1.0f) x = -1.0f;
  return (int16_t)(x * 32768.0f);
}

bool parseWavHeader(File &f) {
  uint8_t riff[12];
  if (f.read(riff, sizeof(riff)) != sizeof(riff)) return false;
  if (memcmp(riff, "RIFF", 4) != 0 ||
      memcmp(riff + 8, "WAVE", 4) != 0) return false;

  bool gotFmt = false;
  bool gotData = false;
  uint8_t chunkHdr[8];

  while (f.available() >= 8) {
    if (f.read(chunkHdr, 8) != 8) return false;

    const uint32_t chunkSize = readLE32(chunkHdr + 4);
    const uint32_t chunkStart = f.position();

    if (memcmp(chunkHdr, "fmt ", 4) == 0) {
      uint8_t fmt[16];
      if (chunkSize < 16 || f.read(fmt, 16) != 16) return false;

      const uint16_t format = readLE16(fmt + 0);
      inputChannels = readLE16(fmt + 2);
      inputRate = readLE32(fmt + 4);
      inputBlockAlign = readLE16(fmt + 12);
      inputBits = readLE16(fmt + 14);

      if (format != 1) return false; // PCM only
      if (inputChannels != 1 && inputChannels != 2) return false;
      if (inputBits != 16 && inputBits != 24) return false;

      const uint16_t expectedAlign =
          inputChannels * (inputBits / 8);
      if (inputBlockAlign != expectedAlign) return false;

      gotFmt = true;
      const uint32_t paddedSize = chunkSize + (chunkSize & 1U);
      if (!f.seek(chunkStart + paddedSize)) return false;
    } else if (memcmp(chunkHdr, "data", 4) == 0) {
      dataChunkSize = chunkSize;
      wavDataBytesRead = 0;
      gotData = true;
      break; // file position is at first PCM byte
    } else {
      const uint32_t paddedSize = chunkSize + (chunkSize & 1U);
      if (!f.seek(chunkStart + paddedSize)) return false;
    }
  }

  return gotFmt && gotData;
}

// ============================================================
// SD / serial / I2S
// ============================================================
bool initSD() {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  return SD.begin(SD_CS_PIN, SPI, SD_SPI_HZ);
}

void resumeSerial() {
  Serial.begin(115200);
  delay(100);
}

// 打开日志文件（首次写表头，之后追加）
void logOpen() {
  logFile = SD.open("/test_log.txt", FILE_APPEND);
  if (!logFile) {
    logFile = SD.open("/test_log.txt", FILE_WRITE);
  }
}

// 同时写到串口和 TF 卡日志
void logPrint(const char *s) {
  Serial.print(s);
  if (logFile) logFile.print(s);
}

void logPrintln(const char *s) {
  Serial.println(s);
  if (logFile) logFile.println(s);
}

bool initI2S(uint32_t rate) {
  I2S.setPins(I2S_BCLK_PIN, I2S_WS_PIN, I2S_DOUT_PIN, I2S_DIN_PIN);
  return I2S.begin(
      I2S_MODE_STD,
      rate,
      I2S_DATA_BIT_WIDTH_16BIT,
      I2S_SLOT_MODE_STEREO,
      I2S_STD_SLOT_BOTH
  );
}

void scanWavFiles() {
  currentStage = STAGE_SCANNING;
  tftDrawStatus();

  testFileCount = 0;
  File root = SD.open("/", FILE_READ);
  if (!root) {
    currentStage = STAGE_ERROR;
    return;
  }

  File entry = root.openNextFile();
  while (entry && testFileCount < MAX_TEST_FILES) {
    if (!entry.isDirectory()) {
      String name = String(entry.name());
      if (name.length() > 4 &&
          name.endsWith(".wav") &&
          name.indexOf('/') < 0 &&
          name.startsWith("44k_")) {
        strncpy(testFiles[testFileCount], name.c_str(), 63);
        testFiles[testFileCount][63] = '\0';
        ++testFileCount;
      }
    }
    entry.close();
    entry = root.openNextFile();
  }
  root.close();
  testFileIndex = testFileCount ? 0 : -1;
}

// ============================================================
// Dump queue / SD writer
// ============================================================
bool enqueueDump(DumpKind kind, const uint8_t *src, size_t len) {
  if (!dumpQueue || !src || len == 0 || len > TX_BLOCK_BYTES) return false;

  DumpPacket packet;
  packet.kind = (uint8_t)kind;
  packet.length = (uint16_t)len;
  memcpy(packet.data, src, len);

  if (xQueueSend(dumpQueue, &packet, 0) != pdTRUE) {
    dumpOverflow = true;
    if (kind == DUMP_RX) ++rxQueueDrops;
    else ++txQueueDrops;
    return false;
  }

  if (kind == DUMP_RX) rxBytesQueued += len;
  else txBytesQueued += len;
  return true;
}

bool writeFileAll(File &file, const uint8_t *data, size_t length) {
  if (!file || !sdMutex) return false;

  bool ok = true;
  size_t offset = 0;
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  while (offset < length) {
    const size_t n = file.write(data + offset, length - offset);
    if (n == 0) {
      ok = false;
      break;
    }
    offset += n;
  }
  xSemaphoreGive(sdMutex);
  return ok;
}

bool flushAccum(uint8_t kind, uint8_t *buffer, size_t &used) {
  if (used == 0) return true;

  File &file = (kind == DUMP_TX) ? txDumpFile : rxDumpFile;
  const size_t n = used;
  const bool ok = writeFileAll(file, buffer, n);

  if (ok) {
    if (kind == DUMP_TX) txBytesSaved += n;
    else rxBytesSaved += n;
  } else {
    ++sdWriteErrors;
    sdWriterFailed = true;
  }
  used = 0;
  return ok;
}

void appendAccum(uint8_t kind, const uint8_t *data, size_t length,
                 uint8_t *buffer, size_t &used) {
  while (length > 0) {
    if (used == SD_ACCUM_BYTES) {
      flushAccum(kind, buffer, used);
    }
    const size_t room = SD_ACCUM_BYTES - used;
    const size_t take = (length < room) ? length : room;
    memcpy(buffer + used, data, take);
    used += take;
    data += take;
    length -= take;
    if (used == SD_ACCUM_BYTES) {
      flushAccum(kind, buffer, used);
    }
  }
}

void sdWriterTask(void *arg) {
  DumpPacket packet;
  size_t txUsed = 0;
  size_t rxUsed = 0;

  while (writerRunning ||
         (dumpQueue && uxQueueMessagesWaiting(dumpQueue) > 0)) {
    if (xQueueReceive(dumpQueue, &packet, pdMS_TO_TICKS(20)) != pdTRUE) {
      continue;
    }

    if (packet.kind == DUMP_TX) {
      appendAccum(DUMP_TX, packet.data, packet.length,
                  txSdAccum, txUsed);
    } else if (packet.kind == DUMP_RX) {
      appendAccum(DUMP_RX, packet.data, packet.length,
                  rxSdAccum, rxUsed);
    }
  }

  flushAccum(DUMP_TX, txSdAccum, txUsed);
  flushAccum(DUMP_RX, rxSdAccum, rxUsed);

  if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
  if (txDumpFile) {
    txDumpFile.flush();
    txDumpFile.close();
  }
  if (rxDumpFile) {
    rxDumpFile.flush();
    rxDumpFile.close();
  }
  if (sdMutex) xSemaphoreGive(sdMutex);

  sdTaskHandle = nullptr;
  vTaskDelete(nullptr);
}

// ============================================================
// WAV reader task: SD reads in 256-frame blocks
// ============================================================
void wavReaderTask(void *arg) {
  const uint32_t bytesPerFrame = inputBlockAlign;

  while (wavDataBytesRead < dataChunkSize) {
    WavBlock block = {};
    const uint32_t remaining = dataChunkSize - wavDataBytesRead;
    // Exactly WAV_FRAMES_PER_BLOCK input frames per read, independent
    // of whether the WAV is 16-bit or 24-bit.
    uint32_t wanted = WAV_FRAMES_PER_BLOCK * bytesPerFrame;
    if (wanted > remaining) wanted = remaining;

    // Keep each block on an integral PCM frame boundary.
    wanted -= wanted % bytesPerFrame;
    if (wanted == 0) {
      wavReadFailed = true;
      ++wavReadErrors;
      break;
    }

    size_t got = 0;
    xSemaphoreTake(sdMutex, portMAX_DELAY);
    while (got < wanted) {
      const size_t n = wavFile.read(block.data + got, wanted - got);
      if (n == 0) break;
      got += n;
    }
    xSemaphoreGive(sdMutex);

    if (got > 0) {
      if ((got % bytesPerFrame) != 0) {
        got -= got % bytesPerFrame;
        wavReadFailed = true;
        ++wavReadErrors;
      }
      if (got > 0) {
        block.length = (uint16_t)got;
        if (xQueueSend(wavQueue, &block, portMAX_DELAY) != pdTRUE) {
          wavReadFailed = true;
          ++wavReadErrors;
          break;
        }
        wavDataBytesRead += got;
        ++wavReadBlocks;
      }
    }

    if (got < wanted) {
      wavReadFailed = true;
      ++wavReadErrors;
      break;
    }
  }

  WavBlock endBlock = {};
  endBlock.eof = 1;
  xQueueSend(wavQueue, &endBlock, portMAX_DELAY);

  wavReaderTaskHandle = nullptr;
  vTaskDelete(nullptr);
}

// ============================================================
// I2S TX / DSP
// ============================================================
bool writeI2SAll(const uint8_t *data, size_t length) {

  size_t offset = 0;

  uint32_t lastProgress = millis();
  uint32_t zeroStreak = 0;

  while (offset < length) {

    const size_t remaining = length - offset;

    ++i2sWriteCalls;

    const size_t n = I2S.write(
        data + offset,
        remaining
    );

    if (n == 0) {

      ++i2sWriteZeroReturns;
      ++zeroStreak;

      if (zeroStreak > i2sWriteMaxZeroStreak) {
        i2sWriteMaxZeroStreak = zeroStreak;
      }

      // 只有持续3秒没有任何写入进展才判定失败
      if ((uint32_t)(millis() - lastProgress) >=
          I2S_WRITE_STALL_TIMEOUT_MS) {

        ++i2sWriteTimeouts;
        ++txWriteErrors;

        return false;
      }

      vTaskDelay(pdMS_TO_TICKS(1));

      continue;
    }

    if (n > remaining) {
      ++txWriteErrors;
      return false;
    }

    // 注意：不再因为一次非4字节对齐的部分写入而立即退出。
    // 后续继续从剩余字节位置写入。
    if ((n % BYTES_PER_FRAME) != 0) {
      ++i2sWriteUnalignedReturns;
    }

    zeroStreak = 0;
    lastProgress = millis();

    // 记录I2S驱动实际接受的数据
    txAcceptedBytes += n;

    // 保存TX RAW
    if (!enqueueDump(DUMP_TX, data + offset, n)) {
      // 不因此中断真实I2S播放。
      // 但最终测试会因TX dump丢块而判定FAIL。
    }

    offset += n;
  }

  return true;
}

bool flushTxBlock() {
  if (txFramesUsed == 0) return true;

  const size_t bytes = txFramesUsed * BYTES_PER_FRAME;
  const bool ok = writeI2SAll((const uint8_t *)txBlock, bytes);
  if (!ok) {
    playbackFailed = true;
    return false;
  }

  txFramesUsed = 0;
  return true;
}

bool pushOutputFrame(float left, float right) {
  txBlock[txFramesUsed * 2] = floatToS16(left);
  txBlock[txFramesUsed * 2 + 1] = floatToS16(right);
  ++txFramesUsed;
  ++totalFramesPushed;

  if (txFramesUsed >= TX_FRAMES_PER_BLOCK) {
    return flushTxBlock();
  }
  return true;
}

void playbackTask(void *arg) {
  WavBlock block;
  const uint32_t bytesPerSample = inputBits / 8;
  const uint32_t bytesPerFrame = inputBlockAlign;

  txFramesUsed = 0;

  // 记录TX开始时RX已经捕获的数据量。
  // 这样可以保留TX启动前的少量RX数据。
  rxStartBytes = rxCapturedBytes;

  txHasStarted = true;

  while (!playbackFailed) {
    if (xQueueReceive(wavQueue, &block, pdMS_TO_TICKS(500)) != pdTRUE) {
      if (wavReaderTaskHandle == nullptr) break;
      continue;
    }

    if (block.eof) break;
    if (block.length == 0 || (block.length % bytesPerFrame) != 0) {
      playbackFailed = true;
      break;
    }

    const uint32_t frameCount = block.length / bytesPerFrame;
    for (uint32_t i = 0; i < frameCount; ++i) {
      const uint8_t *p = block.data + i * bytesPerFrame;
      float inL = 0.0f;
      float inR = 0.0f;

      if (inputBits == 16) {
        const int16_t l = (int16_t)readLE16(p);
        inL = (float)l / 32768.0f;
        if (inputChannels == 2) {
          const int16_t r = (int16_t)readLE16(p + 2);
          inR = (float)r / 32768.0f;
        } else {
          inR = inL;
        }
      } else {
        const int32_t l = decodeS24LE(p);
        inL = (float)l / 8388608.0f;
        if (inputChannels == 2) {
          const int32_t r = decodeS24LE(p + 3);
          inR = (float)r / 8388608.0f;
        } else {
          inR = inL;
        }
      }

      float outL[4];
      float outR[4];
      audioDSP->process1xTo4x(inL, inR, outL, outR);

      for (uint32_t k = 0; k < 4; ++k) {
        if (!pushOutputFrame(outL[k], outR[k])) break;
      }
      if (playbackFailed) break;
    }
  }

  if (!playbackFailed && txFramesUsed > 0) {
    flushTxBlock();
  }

  // If TX failed, keep draining the WAV queue until the reader reaches EOF.
  // This prevents the reader from blocking forever on a full WAV queue.
  if (playbackFailed) {
    bool reachedEof = false;
    const uint32_t drainStart = millis();
    while (!reachedEof && (millis() - drainStart) < 15000) {
      if (xQueueReceive(wavQueue, &block, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (block.eof) reachedEof = true;
      } else if (wavReaderTaskHandle == nullptr) {
        break;
      }
    }
  }

  // 等待I2S驱动中的最后一部分数据进入DMA传输流程
  vTaskDelay(pdMS_TO_TICKS(20));

  // RX目标 = TX开始前已采集数据 + TX实际接受数据 + 尾部保留
  rxTargetBytes =
      rxStartBytes +
      txAcceptedBytes +
      RX_TAIL_BYTES;

  // 必须先设置目标，再通知RX结束
  txHasFinished = true;

  captureRunning = false;

  testEndMs = millis();

  playbackRunning = false;
  playbackTaskHandle = nullptr;
  vTaskDelete(nullptr);
}

// ============================================================
// I2S RX task
// ============================================================
void rxCaptureTask(void *arg) {

  uint8_t rxBuf[TX_BLOCK_BYTES];

  while (true) {

    // TX尚未结束时持续接收。
    // TX结束后，只接收达到目标长度所需的数据。
    if (txHasFinished) {

      const uint32_t captured = rxCapturedBytes;
      const uint32_t target = rxTargetBytes;

      if (captured >= target) {
        break;
      }
    }

    size_t request = sizeof(rxBuf);

    if (txHasFinished) {

      const uint32_t remaining =
          rxTargetBytes - rxCapturedBytes;

      if (remaining < request) {
        request = remaining;
      }

      if (request == 0) {
        break;
      }
    }

    const size_t n = I2S.readBytes(
        (char *)rxBuf,
        request
    );

    if (n > 0) {

      rxCapturedBytes += n;

      ++rxBlocks;

      enqueueDump(DUMP_RX, rxBuf, n);

    } else {

      ++rxReadErrors;

      if (txHasFinished) {
        // TX结束后持续无数据，避免任务永久等待。
        vTaskDelay(pdMS_TO_TICKS(1));
      }
    }
  }

  rxTaskHandle = nullptr;

  vTaskDelete(nullptr);
}

// ============================================================
// Resource / lifecycle
// ============================================================
void resetStats() {
  rxBlocks = 0;
  rxShortBlocks = 0;
  rxReadErrors = 0;
  rxQueueDrops = 0;
  txQueueDrops = 0;
  txWriteErrors = 0;
  sdWriteErrors = 0;
  txBytesQueued = 0;
  rxBytesQueued = 0;
  txBytesSaved = 0;
  rxBytesSaved = 0;
  totalFramesPushed = 0;
  wavReadBlocks = 0;
  wavReadErrors = 0;

  txAcceptedBytes = 0;

  i2sWriteCalls = 0;
  i2sWriteZeroReturns = 0;
  i2sWriteMaxZeroStreak = 0;
  i2sWriteTimeouts = 0;
  i2sWriteUnalignedReturns = 0;

  rxCapturedBytes = 0;

  txHasStarted = false;
  txHasFinished = false;

  rxStartBytes = 0;
  rxTargetBytes = 0;

  playbackFailed = false;
  wavReadFailed = false;
  sdWriterFailed = false;
  dumpOverflow = false;
  wavDataBytesRead = 0;
  txFramesUsed = 0;
  testStartMs = 0;
  testEndMs = 0;
}

void waitTaskExit(TaskHandle_t *handle, uint32_t timeoutMs) {
  const uint32_t start = millis();
  while (*handle != nullptr && (millis() - start) < timeoutMs) {
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void cleanupQueues() {
  if (wavQueue) {
    vQueueDelete(wavQueue);
    wavQueue = nullptr;
  }
  if (dumpQueue) {
    vQueueDelete(dumpQueue);
    dumpQueue = nullptr;
  }
}

void printTestSummary() {
  const uint32_t elapsed =
      (testEndMs >= testStartMs) ? (testEndMs - testStartMs) : 0;

  char line[160];
  const char *fname = (testFileIndex >= 0 && testFileIndex < testFileCount)
                      ? testFiles[testFileIndex] : "--";

  logOpen();

  logPrintln("");
  logPrintln("========== TEST SUMMARY ==========");

  snprintf(line, sizeof(line), "File: %s", fname);
  logPrintln(line);
  snprintf(line, sizeof(line), "Input/output rate: %lu / %lu Hz",
           (unsigned long)inputRate, (unsigned long)outputRate);
  logPrintln(line);
  snprintf(line, sizeof(line), "Elapsed: %lu ms", (unsigned long)elapsed);
  logPrintln(line);
  snprintf(line, sizeof(line), "WAV read blocks/errors: %lu / %lu",
           (unsigned long)wavReadBlocks, (unsigned long)wavReadErrors);
  logPrintln(line);
  snprintf(line, sizeof(line),
           "TX frames: %lu, TX dump queued/saved: %lu / %lu bytes",
           (unsigned long)totalFramesPushed,
           (unsigned long)txBytesQueued,
           (unsigned long)txBytesSaved);
  logPrintln(line);
  snprintf(line, sizeof(line), "TX write errors/queue drops: %lu / %lu",
           (unsigned long)txWriteErrors, (unsigned long)txQueueDrops);
  logPrintln(line);
  snprintf(line, sizeof(line), "RX blocks/short/read errors: %lu / %lu / %lu",
           (unsigned long)rxBlocks, (unsigned long)rxShortBlocks,
           (unsigned long)rxReadErrors);
  logPrintln(line);
  snprintf(line, sizeof(line), "RX dump queued/saved: %lu / %lu bytes",
           (unsigned long)rxBytesQueued, (unsigned long)rxBytesSaved);
  logPrintln(line);
  snprintf(line, sizeof(line), "RX queue drops: %lu", (unsigned long)rxQueueDrops);
  logPrintln(line);
  snprintf(line, sizeof(line), "SD write errors: %lu", (unsigned long)sdWriteErrors);
  logPrintln(line);

  logPrintln("");
  logPrintln("========== I2S TX DIAGNOSTICS ==========");

  snprintf(line, sizeof(line), "DSP generated frames: %lu",
           (unsigned long)totalFramesPushed);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S accepted bytes: %lu",
           (unsigned long)txAcceptedBytes);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S accepted frames: %lu",
           (unsigned long)(txAcceptedBytes / BYTES_PER_FRAME));
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S write calls: %lu",
           (unsigned long)i2sWriteCalls);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S zero returns: %lu",
           (unsigned long)i2sWriteZeroReturns);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S max zero streak: %lu",
           (unsigned long)i2sWriteMaxZeroStreak);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S write timeouts: %lu",
           (unsigned long)i2sWriteTimeouts);
  logPrintln(line);
  snprintf(line, sizeof(line), "I2S unaligned returns: %lu",
           (unsigned long)i2sWriteUnalignedReturns);
  logPrintln(line);
  snprintf(line, sizeof(line), "RX captured bytes: %lu",
           (unsigned long)rxCapturedBytes);
  logPrintln(line);
  snprintf(line, sizeof(line), "RX target bytes: %lu",
           (unsigned long)rxTargetBytes);
  logPrintln(line);

  logPrintln("========================================");

  const bool pass =
      !playbackFailed &&
      !wavReadFailed &&
      !sdWriterFailed &&
      !dumpOverflow &&
      txWriteErrors == 0 &&
      txQueueDrops == 0 &&
      rxQueueDrops == 0 &&
      sdWriteErrors == 0 &&
      wavReadErrors == 0 &&
      txBytesQueued == txBytesSaved &&
      rxBytesQueued == rxBytesSaved &&
      txAcceptedBytes == txBytesQueued &&
      txBytesQueued == (uint32_t)totalFramesPushed * BYTES_PER_FRAME;

  snprintf(line, sizeof(line), "RESULT: %s",
           pass ? "PASS (software counters)" :
                  "FAIL (inspect counters/RAW files)");
  logPrintln(line);
  logPrintln("==================================");

  if (logFile) {
    logFile.flush();
    logFile.close();
  }
}

void finishCurrentTest() {
  if (!testActive) return;

  currentStage = STAGE_FINISHING;
  tftDrawStatus();

  // Playback task has stopped capture after its final tail delay.
  waitTaskExit(&wavReaderTaskHandle, 10000);
  waitTaskExit(&playbackTaskHandle, 5000);

  // Usually RX readBytes() completes a block quickly. If it remains blocked,
  // end I2S to release the read, then wait for the task to exit.
  waitTaskExit(&rxTaskHandle, 5000);
  if (rxTaskHandle != nullptr) {
    I2S.end();
    waitTaskExit(&rxTaskHandle, 1500);
  } else {
    I2S.end();
  }

  // WAV reader has exited; close the source file under the SD mutex.
  if (sdMutex) xSemaphoreTake(sdMutex, portMAX_DELAY);
  if (wavFile) wavFile.close();
  if (sdMutex) xSemaphoreGive(sdMutex);

  // All producers have stopped. Let the writer drain and close RAW files.
  writerRunning = false;
  waitTaskExit(&sdTaskHandle, 10000);

  resumeSerial();
  printTestSummary();

  if (audioDSP) {
    delete audioDSP;
    audioDSP = nullptr;
  }

  cleanupQueues();
  testActive = false;
  playbackRunning = false;
  captureRunning = false;
}

bool startFileTest(const char *filename) {
  currentStage = STAGE_INIT;
  tftDrawStatus();
  resetStats();

  const String fullPath = String("/") + filename;
  wavFile = SD.open(fullPath.c_str(), FILE_READ);
  if (!wavFile) {
    Serial.printf("ERROR: cannot open %s\n", fullPath.c_str());
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  if (!parseWavHeader(wavFile)) {
    wavFile.close();
    Serial.printf("ERROR: invalid/unsupported WAV: %s\n", fullPath.c_str());
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  if (inputRate != I2S_RATE_INPUT_ONLY) {
    wavFile.close();
    Serial.printf("SKIP: %s is %lu Hz, only 44100 Hz is selected\n",
        fullPath.c_str(), (unsigned long)inputRate);
    return false;
  }

  const uint32_t expectedBlockAlign = inputChannels * (inputBits / 8);
  if (inputBlockAlign != expectedBlockAlign ||
      dataChunkSize < inputBlockAlign) {
    wavFile.close();
    Serial.println("ERROR: invalid WAV block alignment/data size");
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  if (audioDSP) {
    delete audioDSP;
    audioDSP = nullptr;
  }
  audioDSP = new SFFAudioDSP((double)inputRate);
  if (!audioDSP) {
    wavFile.close();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }
  audioDSP->setMode(ApodizingPreFIR::NATURAL_AIR);

  outputRate = inputRate * I2S_RATE_MULTIPLIER;
  tftDrawStatus();

  // GPIO1 is UART TX and I2S DOUT. Disable UART before I2S starts.
  Serial.flush();
  Serial.end();
  delay(50);

  if (!initI2S(outputRate)) {
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  char txName[32];
  char rxName[32];
  snprintf(txName, sizeof(txName), "/tx_%02d.raw", testFileIndex);
  snprintf(rxName, sizeof(rxName), "/rx_%02d.raw", testFileIndex);

  SD.remove(txName);
  SD.remove(rxName);
  txDumpFile = SD.open(txName, FILE_WRITE);
  rxDumpFile = SD.open(rxName, FILE_WRITE);

  if (!txDumpFile || !rxDumpFile) {
    if (txDumpFile) txDumpFile.close();
    if (rxDumpFile) rxDumpFile.close();
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  wavQueue = xQueueCreate(WAV_QUEUE_DEPTH, sizeof(WavBlock));
  dumpQueue = xQueueCreate(DUMP_QUEUE_DEPTH, sizeof(DumpPacket));
  if (!wavQueue || !dumpQueue) {
    cleanupQueues();
    txDumpFile.close();
    rxDumpFile.close();
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  writerRunning = true;
  if (xTaskCreatePinnedToCore(sdWriterTask, "sd_writer", 6144, nullptr,
                              2, &sdTaskHandle, 0) != pdPASS) {
    writerRunning = false;
    cleanupQueues();
    txDumpFile.close();
    rxDumpFile.close();
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  captureRunning = true;
  if (xTaskCreatePinnedToCore(rxCaptureTask, "i2s_rx", 4096, nullptr,
                              20, &rxTaskHandle, 0) != pdPASS) {
    captureRunning = false;
    writerRunning = false;
    waitTaskExit(&sdTaskHandle, 5000);
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    cleanupQueues();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  if (xTaskCreatePinnedToCore(wavReaderTask, "wav_reader", 6144, nullptr,
                              4, &wavReaderTaskHandle, 1) != pdPASS) {
    captureRunning = false;
    writerRunning = false;
    waitTaskExit(&rxTaskHandle, 2000);
    waitTaskExit(&sdTaskHandle, 5000);
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    cleanupQueues();
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  playbackRunning = true;
  testActive = true;
  testStartMs = millis();

  if (xTaskCreatePinnedToCore(playbackTask, "dsp_i2s_tx", 6144, nullptr,
                              6, &playbackTaskHandle, 1) != pdPASS) {
    playbackRunning = false;
    captureRunning = false;

    WavBlock discardBlock;
    const uint32_t drainStart = millis();
    while (wavReaderTaskHandle != nullptr &&
           (uint32_t)(millis() - drainStart) < 10000) {
      xQueueReceive(
          wavQueue,
          &discardBlock,
          pdMS_TO_TICKS(100)
      );
    }
    waitTaskExit(&wavReaderTaskHandle, 1000);

    waitTaskExit(&rxTaskHandle, 2000);
    writerRunning = false;
    waitTaskExit(&sdTaskHandle, 5000);
    I2S.end();
    resumeSerial();
    if (wavFile) wavFile.close();
    cleanupQueues();
    testActive = false;
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    return false;
  }

  currentStage = STAGE_RUNNING;
  tftDrawStatus();
  return true;
}

// ============================================================
// Arduino setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- SFF-FMDAC ESP32 AutoTest buffered revision ---");

  tftInit();
  tftDrawHeader();

  currentStage = STAGE_IDLE;
  tftDrawStatus();

  pinMode(AMP_EN_PIN, OUTPUT);
  digitalWrite(AMP_EN_PIN, HIGH);

  if (!initSD()) {
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    Serial.println("ERROR: TF mount failed");
    return;
  }

  sdMutex = xSemaphoreCreateMutex();
  if (!sdMutex) {
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    Serial.println("ERROR: cannot create SD mutex");
    return;
  }

  scanWavFiles();
  if (testFileCount == 0) {
    currentStage = STAGE_ERROR;
    tftDrawStatus();
    Serial.println("ERROR: no 44k_*.wav files in SD root");
    return;
  }

  Serial.printf("Found %d 44.1kHz candidate WAV files\n", testFileCount);

  testFileIndex = 0;
  if (!startFileTest(testFiles[testFileIndex])) {
    currentStage = STAGE_ERROR;
    tftDrawStatus();
  }
}

void loop() {
  if (testActive && playbackRunning) {
    const uint32_t now = millis();
    if (now - lastTftUpdate >= 1000) {
      lastTftUpdate = now;
      tftDrawStatus();
    }
    delay(2);
    return;
  }

  if (testActive && !playbackRunning) {
    finishCurrentTest();

    // Move to next candidate file.
    ++testFileIndex;
    while (testFileIndex < testFileCount) {
      if (startFileTest(testFiles[testFileIndex])) {
        return;
      }
      // A non-44.1k or unreadable file is not silently treated as PASS.
      if (currentStage == STAGE_ERROR) return;
      ++testFileIndex;
    }

    currentStage = STAGE_DONE_ALL;
    tftDrawStatus();
    Serial.println("ALL TEST FILES FINISHED");
    return;
  }

  delay(20);
}
