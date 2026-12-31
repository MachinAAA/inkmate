#include "audio_rec.h"
#include "pins.h"
#include <Arduino.h>
#include <SD_MMC.h>
#include <FS.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <sys/time.h>

static constexpr uint32_t REC_SAMPLE_RATE = 16000;
// Split threshold just under FAT32 4GB-1 limit (3.8GB PCM data bytes per part)
static constexpr uint64_t MAX_WAV_DATA_BYTES = 3800000000ULL;

namespace {
struct RecMsg { uint8_t type; }; // type: 1=start, 0=stop
QueueHandle_t gRecQ = nullptr;
SemaphoreHandle_t gPrefsMutex = nullptr;
Preferences gPrefs;
bool gPrefsReady = false;

void prefsSaveCounter(uint32_t v) {
    if (xSemaphoreTake(gPrefsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        if (!gPrefsReady) { gPrefs.begin("inkmate", false); gPrefsReady = true; }
        gPrefs.putUInt("lastRecId", v);
        xSemaphoreGive(gPrefsMutex);
    }
}

void writeLe32(uint8_t* p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
void writeLe16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }

bool buildWavHeader(uint8_t h[44], uint32_t dataBytes) {
    memset(h, 0, 44);
    memcpy(h + 0, "RIFF", 4); writeLe32(h + 4, 36 + dataBytes); memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4); writeLe32(h + 16, 16); writeLe16(h + 20, 1);
    writeLe16(h + 22, 1); // mono
    writeLe32(h + 24, REC_SAMPLE_RATE); writeLe32(h + 28, REC_SAMPLE_RATE * 2);
    writeLe16(h + 32, 2); writeLe16(h + 34, 16); // 16-bit mono
    memcpy(h + 36, "data", 4); writeLe32(h + 40, dataBytes);
    return true;
}

bool finalizeHeader(fs::File& f, uint32_t dataBytes) {
    uint8_t b[4];
    writeLe32(b, 36 + dataBytes);
    f.seek(4); f.write(b, 4);
    writeLe32(b, dataBytes);
    f.seek(40); f.write(b, 4);
    f.flush();
    return true;
}

// Find a brand-new serial number >= nextCandidate that does not exist on SD -> never overwrite.
uint32_t findFreshRecNumber(uint32_t minCandidate) {
    uint32_t n = minCandidate;
    char path[40];
    for (int guard = 0; guard < 100000; ++guard) {
        snprintf(path, sizeof(path), "/REC/REC_%06lu.wav", (unsigned long)n);
        if (!SD_MMC.exists(path)) return n;
        n++;
    }
    return n;
}

uint32_t scanMaxExistingSerial() {
    uint32_t maxId = 0;
    File root = SD_MMC.open("/REC");
    if (!root) return 0;
    File entry = root.openNextFile();
    while (entry) {
        if (!entry.isDirectory()) {
            String nm = entry.name();
            int idx = nm.lastIndexOf("REC_");
            if (idx >= 0) {
                long id = strtol(nm.c_str() + idx + 4, nullptr, 10);
                if (id > 0 && (uint32_t)id > maxId) maxId = (uint32_t)id;
            }
        }
        entry = root.openNextFile();
    }
    root.close();
    return maxId;
}
} // namespace

void AudioRecorder::begin() {
    gRecQ = xQueueCreate(8, sizeof(RecMsg));
    gPrefsMutex = xSemaphoreCreateMutex();
    pinMode(PIN_LED_REC, OUTPUT);
    digitalWrite(PIN_LED_REC, LOW);
    mountSd();
    xTaskCreatePinnedToCore(taskEntry, "inkmate_rec", 8192, this, 2, nullptr, 0);
}

bool AudioRecorder::mountSd() {
    if (sdReady) return true;
    // SD_MMC 1-bit mode via IO MUX/matrix pins 13/14/15; never block on CD pin 21; never auto-format user card
    SD_MMC.end();
    SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0);
    sdReady = SD_MMC.begin("/sdcard", true, false, 20000000);
    if (sdReady) {
        if (!SD_MMC.exists("/REC")) SD_MMC.mkdir("/REC");
        lastErrCode = 0;
    } else {
        strncpy(errMsg, "SD_MMC mount failed (insert FAT32 card?)", sizeof(errMsg) - 1);
    }
    return sdReady;
}

bool AudioRecorder::startRecording() {
    if (isRecording()) return true;
    if (!sdOk()) {
        if (!mountSd()) return false;
    }
    state = REC_STARTING;
    RecMsg m{1};
    xQueueSend(gRecQ, &m, 0);
    return true;
}

void AudioRecorder::stopRecording() {
    if (!isRecording()) return;
    RecMsg m{0};
    xQueueSend(gRecQ, &m, pdMS_TO_TICKS(50));
}

uint64_t AudioRecorder::sdFreeMB() {
    if (!sdOk()) return 0;
    uint64_t total = SD_MMC.totalBytes();
    uint64_t used = SD_MMC.usedBytes();
    if (total <= used) return 0;
    return (total - used) / (1024ULL * 1024ULL);
}

void AudioRecorder::copyCurrentName(char* out, size_t maxLen) const {
    if (!maxLen) return;
    strncpy(out, curName, maxLen - 1);
    out[maxLen - 1] = '\0';
}

void AudioRecorder::taskEntry(void* arg) {
    static_cast<AudioRecorder*>(arg)->runLoop();
}

void AudioRecorder::runLoop() {
    uint32_t nextSeq = 1;
    // Read persisted last serial (once)
    {
        Preferences p;
        if (p.begin("inkmate", true)) {
            nextSeq = p.getUInt("lastRecId", 0) + 1;
            p.end();
        }
    }

    bool runningSession = false;
    fs::File f;
    uint64_t partDataBytes = 0;
    uint64_t totalSessionBytes = 0;
    uint32_t startMs = 0;
    uint32_t lastTick = 0;
    uint32_t lastSync = 0;
    bool i2sInstalled = false;
    uint8_t partNum = 1;
    const size_t SAMP_PER_READ = 512; // 512 x 32-bit = 2048B read -> 1024B 16-bit PCM per chunk (~32ms audio)
    uint32_t raw32[SAMP_PER_READ];
    uint8_t pcm16[SAMP_PER_READ * 2];

    auto i2sStart = []() -> bool {
        i2s_config_t cfg = {};
        cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
        cfg.sample_rate = REC_SAMPLE_RATE;
        cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
        cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT; // INMP441 L/R tied to GND = left slot
        cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
        cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
        cfg.dma_buf_count = 8;   // 8 buffers x 1024 samples -> ~512ms I2S DMA capacity
        cfg.dma_buf_len = 1024;
        cfg.use_apll = false;
        cfg.tx_desc_auto_clear = false;
        esp_err_t err = i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr);
        if (err != ESP_OK) return false;
        i2s_pin_config_t pins = {};
        pins.bck_io_num = PIN_MIC_SCK;
        pins.ws_io_num = PIN_MIC_WS;
        pins.data_out_num = I2S_PIN_NO_CHANGE;
        pins.data_in_num = PIN_MIC_SD;
        if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
            i2s_driver_uninstall(I2S_NUM_0);
            return false;
        }
        i2s_zero_dma_buffer(I2S_NUM_0);
        return true;
    };

    auto openNewPart = [&]() -> bool {
        char relPath[36];
        uint32_t n = nextSeq;
        // Ensure directory exists
        if (!SD_MMC.exists("/REC")) SD_MMC.mkdir("/REC");
        char fullPath[48];
        do {
            snprintf(relPath, sizeof(relPath), "REC_%06lu.wav", (unsigned long)n);
            snprintf(fullPath, sizeof(fullPath), "/%s", relPath);
            if (SD_MMC.exists(fullPath)) { n++; continue; }
            break;
        } while (n < 999999UL);

        nextSeq = n + 1;
        prefsSaveCounter(n);
        if (f) { f.close(); }
        f = SD_MMC.open(fullPath, FILE_WRITE);
        if (!f) {
            strncpy(errMsg, "Cannot create WAV file on SD", sizeof(errMsg) - 1);
            return false;
        }
        uint8_t hdr[44];
        buildWavHeader(hdr, 0);
        if (f.write(hdr, 44) != 44) {
            f.close();
            strncpy(errMsg, "WAV header write failed (card full?)", sizeof(errMsg) - 1);
            return false;
        }
        partDataBytes = 0;
        partNum++;
        strncpy(curName, relPath, sizeof(curName) - 1);
        curName[sizeof(curName) - 1] = 0;
        fileCounter = n;
        return true;
    };

    while (true) {
        RecMsg msg{};
        // Non-blocking poll of control queue while running, blocking briefly while idle
        TickType_t waitTicks = (state == REC_RECORDING) ? 0 : pdMS_TO_TICKS(200);
        if (xQueueReceive(gRecQ, &msg, waitTicks) == pdTRUE) {
            if (msg.type == 1 && !runningSession) {
                // START session
                errMsg[0] = 0;
                if (!sdReady) {
                    if (!mountSd()) { state = REC_ERROR; continue; }
                }
                if (!i2sInstalled) {
                    if (!i2sStart()) {
                        state = REC_ERROR;
                        strncpy(errMsg, "I2S driver install failed", sizeof(errMsg) - 1);
                        continue;
                    }
                    i2sInstalled = true;
                }
                partNum = 0; // openNewPart pre-increments -> becomes 1
                totalSessionBytes = 0;
                if (!openNewPart()) {
                    if (i2sInstalled) { i2s_driver_uninstall(I2S_NUM_0); i2sInstalled = false; }
                    state = REC_ERROR;
                    continue;
                }
                runSec = 0;
                startMs = lastTick = lastSync = millis();
                runningSession = true;
                state = REC_RECORDING;
            } else if (msg.type == 0 && runningSession) {
                // STOP session cleanly
                if (f) {
                    finalizeHeader(f, (uint32_t)partDataBytes);
                    f.close();
                }
                if (i2sInstalled) { i2s_driver_uninstall(I2S_NUM_0); i2sInstalled = false; }
                runningSession = false;
                state = REC_IDLE;
            }
        }

        if (!runningSession) {
            // Clear red LED if state went error
            digitalWrite(PIN_LED_REC, LOW);
            continue;
        }

        digitalWrite(PIN_LED_REC, HIGH); // red recording LED on while recording

        // Read I2S DMA frames (32-bit slots) and pack to 16-bit mono
        size_t bytesRead = 0;
        esp_err_t rerr = i2s_read(I2S_NUM_0, raw32, sizeof(raw32), &bytesRead, pdMS_TO_TICKS(80));
        if (rerr == ESP_OK && bytesRead > 0) {
            size_t samples = bytesRead / 4;
            for (size_t i = 0; i < samples; ++i) {
                // INMP441 24-bit sample sits MSB-aligned in 32-bit slot; apply ~6 dB digital gain with saturation
                int32_t v = ((int32_t)raw32[i]) >> 15;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                pcm16[i * 2] = (uint8_t)(v & 0xFF);
                pcm16[i * 2 + 1] = (uint8_t)((v >> 8) & 0xFF);
            }
            size_t pcmBytes = samples * 2;
            if (f.write(pcm16, pcmBytes) != pcmBytes) {
                // SD write failure (e.g. card full) -> close cleanly and mark error
                finalizeHeader(f, (uint32_t)partDataBytes);
                f.close();
                if (i2sInstalled) { i2s_driver_uninstall(I2S_NUM_0); i2sInstalled = false; }
                runningSession = false;
                state = REC_ERROR;
                strncpy(errMsg, "SD write failed during recording", sizeof(errMsg) - 1);
                digitalWrite(PIN_LED_REC, LOW);
                continue;
            }
            partDataBytes += pcmBytes;
            totalSessionBytes += pcmBytes;

            // Auto-split before FAT32 4GB limit -> start next serial part cleanly
            if (partDataBytes >= MAX_WAV_DATA_BYTES) {
                finalizeHeader(f, (uint32_t)partDataBytes);
                f.close();
                f = fs::File();
                // Keep I2S running while opening next file (DMA ring holds 0.5s; open takes <50ms)
                if (!openNewPart()) {
                    if (i2sInstalled) { i2s_driver_uninstall(I2S_NUM_0); i2sInstalled = false; }
                    runningSession = false;
                    state = REC_ERROR;
                    digitalWrite(PIN_LED_REC, LOW);
                    continue;
                }
            }

            uint32_t now = millis();
            if (now - lastTick >= 1000) {
                uint32_t sec = (now - lastTick) / 1000;
                lastTick += sec * 1000;
                runSec = (now - startMs) / 1000;
            }
            if (now - lastSync >= 15000) {
                finalizeHeader(f, (uint32_t)partDataBytes); // periodic header checkpoint for power-loss resilience
                f.seek(44 + partDataBytes);
                lastSync = now;
            }
        }
    }
}
