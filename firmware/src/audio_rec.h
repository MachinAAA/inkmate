#pragma once
#include <stdint.h>
#include <stddef.h>

enum RecRunState : uint8_t { REC_IDLE = 0, REC_STARTING = 1, REC_RECORDING = 2, REC_ERROR = 3 };

// SD_MMC 1-bit recorder with dedicated FreeRTOS capture task (so e-paper refresh never drops I2S samples).
class AudioRecorder {
public:
    void begin();                       // init SD_MMC 1-bit + start background task
    bool mountSd();                     // attempt SD_MMC mount (1-bit, never auto-format card); returns sdReady
    bool startRecording();              // queue start command; returns false immediately if SD not mounted or already recording
    void stopRecording();               // request stop (task backfills WAV header & closes file cleanly)
    bool isRecording() const { return state == REC_RECORDING || state == REC_STARTING; }
    uint8_t getState() const { return state; }
    uint32_t elapsedSec() const { return runSec; }
    uint32_t currentFileIndex() const { return fileCounter; }
    bool sdOk() const { return sdReady; }
    uint64_t sdFreeMB();
    void copyCurrentName(char* out, size_t maxLen) const;
    const char* lastError() const { return errMsg; }

private:
    volatile uint8_t state = REC_IDLE;
    volatile uint32_t runSec = 0;
    volatile uint32_t fileCounter = 0;
    volatile uint32_t sessionParts = 0;
    volatile bool sdReady = false;
    volatile uint32_t lastErrCode = 0;
    char curName[20] = {0};
    char errMsg[48] = {0};
    static void taskEntry(void* arg);
    void runLoop();
};
