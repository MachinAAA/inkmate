/*
 * InkMate 墨伴 — ESP32-S3-WROOM-1-N8R8 firmware (Arduino-ESP32 2.x built-in libraries only).
 * Libraries used: SPI, SD_MMC, LittleFS, FS, Preferences, driver/i2s.h (ESP-IDF built-in). Zero third-party libs.
 */
#include <Arduino.h>
#include <SPI.h>
#include <LittleFS.h>
#include <SD_MMC.h>
#include <FS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <sys/time.h>
#include <math.h>
#include <string.h>

#include "pins.h"
#include "protocol.h"
#include "epd_driver.h"
#include "ui_draw.h"
#include "audio_rec.h"

static constexpr char FW_VERSION[] = "InkMate-1.0";
static constexpr uint8_t MAX_PAGES = 12;
static constexpr size_t PAGE_BYTES = Canvas::SIZE; // 4736
static constexpr uint8_t POMO_IDLE = 0, POMO_RUN = 1, POMO_PAUSE = 2, POMO_FINISHED = 3;
static constexpr uint8_t POMO_MAX_MIN = 99;
static constexpr uint32_t IDLE_LIGHT_SLEEP_MS = 180000UL; // 3 min on-battery idle -> light sleep (e-paper image persists)

EpdSsd1680 epd;
AudioRecorder recorder;

// UI state
enum UiMode : uint8_t { UI_POMO = 0, UI_PAGES = 1 };
UiMode uiMode = UI_POMO;
Canvas uiCanvas;
uint8_t pageCount = 0;
uint8_t currentViewPage = 0;
bool uiDirty = true;
uint32_t nextUiMs = 0;
bool pendingFullRefresh = false;

// Pomodoro state
uint8_t pomoState = POMO_IDLE;
uint8_t pomoMinSet = 25;
uint32_t pomoRemainSec = 25 * 60;
uint32_t pomoTotalSec = 25 * 60;
uint32_t pomoLastTickMs = 0;
uint32_t pomoCarryMs = 0;
bool timeSynced = false;
uint32_t lastActivityMs = 0;
uint32_t lastRecBadgeMs = 0;

// LittleFS page transfer session state
File tmpPageFile;
bool tmpPageOpen = false;
uint32_t tmpWrittenMax = 0;

// Non-blocking beep sequencer (active buzzer via Q5 NPN, HIGH = sound)
static const uint16_t BP_SHORT[]  = {80, 60, 0};
static const uint16_t BP_DOUBLE[] = {70, 90, 70, 60, 0};
static const uint16_t BP_TRIPLE[] = {200, 140, 200, 140, 200, 200, 0};
const uint16_t* curBeepPat = nullptr;
uint8_t beepStep = 0;
uint32_t beepNextMs = 0;

void startBeep(const uint16_t* pat) {
    curBeepPat = pat;
    beepStep = 0;
    beepNextMs = millis();
    digitalWrite(PIN_BUZ, LOW);
}

void tickBeep(uint32_t now) {
    if (!curBeepPat) return;
    if ((int32_t)(now - beepNextMs) < 0) return;
    uint16_t dur = curBeepPat[beepStep];
    if (dur == 0) {
        digitalWrite(PIN_BUZ, LOW);
        curBeepPat = nullptr;
        return;
    }
    bool on = ((beepStep % 2) == 0);
    digitalWrite(PIN_BUZ, on ? HIGH : LOW);
    beepNextMs = now + dur;
    beepStep++;
}

// ---------------- LittleFS page cache helpers ----------------
void slotPath(uint8_t slot, char* out, size_t maxLen) {
    snprintf(out, maxLen, "/pg_%02u.bin", (unsigned)slot);
}

void loadPageMeta() {
    Preferences p;
    if (p.begin("inkmate", true)) {
        pageCount = p.getUChar("pgCount", 0);
        if (pageCount > MAX_PAGES) pageCount = MAX_PAGES;
        uint8_t cur = p.getUChar("pgCur", 0);
        currentViewPage = (pageCount > 0 && cur < pageCount) ? cur : 0;
        p.end();
    }
}

void savePageCount(uint8_t cnt) {
    pageCount = (cnt > MAX_PAGES) ? MAX_PAGES : cnt;
    if (currentViewPage >= pageCount && pageCount > 0) currentViewPage = 0;
    Preferences p;
    if (p.begin("inkmate", false)) {
        p.putUChar("pgCount", pageCount);
        p.putUChar("pgCur", currentViewPage);
        p.end();
    }
}

bool loadCachedPage(uint8_t slot, uint8_t* out) {
    if (slot >= MAX_PAGES) return false;
    char path[16];
    slotPath(slot, path, sizeof(path));
    File f = LittleFS.open(path, "r");
    if (!f) return false;
    if (f.size() < PAGE_BYTES) { f.close(); return false; }
    size_t n = f.read(out, PAGE_BYTES);
    f.close();
    return n == PAGE_BYTES;
}

// ---------------- Pomodoro state machine ----------------
void pomoAction(uint8_t action, uint8_t durMin) {
    uint32_t now = millis();
    lastActivityMs = now;
    switch (action) {
        case 0: // stop to idle
            pomoState = POMO_IDLE;
            if (durMin >= 1 && durMin <= POMO_MAX_MIN) pomoMinSet = durMin;
            pomoRemainSec = (uint32_t)pomoMinSet * 60;
            pomoTotalSec = pomoRemainSec;
            pomoCarryMs = 0;
            break;
        case 1: // start or resume
            if (durMin >= 1 && durMin <= POMO_MAX_MIN) pomoMinSet = durMin;
            if (pomoState == POMO_IDLE || pomoState == POMO_FINISHED) {
                pomoRemainSec = (uint32_t)pomoMinSet * 60;
                pomoTotalSec = pomoRemainSec;
                pomoCarryMs = 0;
            }
            pomoLastTickMs = now;
            pomoState = POMO_RUN;
            break;
        case 2: // pause / resume toggle
            if (pomoState == POMO_RUN) {
                pomoState = POMO_PAUSE;
            } else if (pomoState == POMO_PAUSE) {
                pomoLastTickMs = now;
                pomoState = POMO_RUN;
            } else if (pomoState == POMO_IDLE) {
                pomoRemainSec = (uint32_t)pomoMinSet * 60;
                pomoTotalSec = pomoRemainSec;
                pomoCarryMs = 0;
                pomoLastTickMs = now;
                pomoState = POMO_RUN;
            }
            break;
        case 3: // set duration (idle)
            if (durMin >= 1 && durMin <= POMO_MAX_MIN) pomoMinSet = durMin;
            pomoState = POMO_IDLE;
            pomoRemainSec = (uint32_t)pomoMinSet * 60;
            pomoTotalSec = pomoRemainSec;
            pomoCarryMs = 0;
            break;
        default:
            break;
    }
    uiDirty = true;
    nextUiMs = 0; // refresh promptly on explicit command
}

void tickPomodoro(uint32_t now) {
    if (pomoState != POMO_RUN) return;
    if (now < pomoLastTickMs) { pomoLastTickMs = now; return; } // millis wrap guard
    uint32_t dt = now - pomoLastTickMs;
    pomoLastTickMs = now;
    pomoCarryMs += dt;
    if (pomoCarryMs >= 1000) {
        uint32_t wholeSec = pomoCarryMs / 1000;
        pomoCarryMs %= 1000;
        if (pomoRemainSec > wholeSec) pomoRemainSec -= wholeSec;
        else pomoRemainSec = 0;
        uiDirty = true;
        if (pomoRemainSec == 0) {
            pomoState = POMO_FINISHED; // NEVER auto-enter break loop; signal user only
            startBeep(BP_TRIPLE);
        }
    }
}

// ---------------- Local UI rendering ----------------
void buildPomodoroCanvas() {
    Canvas& c = uiCanvas;
    c.clearWhite();
    c.fillRect(0, 0, Canvas::W, 20, true);
    char buf[40];
    uint32_t bmv = (uint32_t)analogReadMilliVolts(PIN_VBAT_ADC) * 2U;
    snprintf(buf, sizeof(buf), "INKMATE %u.%02uV", (unsigned)(bmv / 1000), (unsigned)((bmv % 1000) / 10));
    c.drawText(6, 5, buf, 1, false);

    bool usb = analogReadMilliVolts(PIN_USB_DET) > 2000;
    bool chg = digitalRead(PIN_CHRG_SNS) == LOW;
    const char* pwrTxt = chg && usb ? "CHG" : (usb ? "USB" : "BAT");
    c.drawText(Canvas::W - Canvas::textWidth(pwrTxt, 1) - 6, 5, pwrTxt, 1, false);

    // Center mode label
    const char* label = "POMODORO";
    if (pomoState == POMO_RUN) label = "POMODORO RUN";
    else if (pomoState == POMO_PAUSE) label = "PAUSED";
    else if (pomoState == POMO_FINISHED) label = "TIME UP!";
    c.drawTextCentered(Canvas::W / 2, 25, label, 2, true);

    uint32_t mm = pomoRemainSec / 60;
    uint32_t ss = pomoRemainSec % 60;
    snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned)mm, (unsigned)ss);
    c.drawTextCentered(Canvas::W / 2, 45, buf, 5, true); // 25x35 px digits at scale 5

    float ratio = 0.0f;
    if (pomoTotalSec > 0) ratio = 1.0f - (float)pomoRemainSec / (float)pomoTotalSec;
    if (pomoState == POMO_FINISHED) ratio = 1.0f;
    c.drawProgressBar(28, 91, 240, 9, ratio);

    const char* hint = "KNOB: SET MIN | PRESS: START";
    if (pomoState == POMO_RUN) hint = "PRESS: PAUSE  2x: PAGES";
    else if (pomoState == POMO_PAUSE) hint = "PRESS: RESUME  2x: PAGES";
    else if (pomoState == POMO_FINISHED) hint = "DONE - PRESS KNOB TO RESET";
    c.drawTextCentered(Canvas::W / 2, 105, hint, 1, true);

    if (recorder.isRecording()) {
        char recbuf[40];
        snprintf(recbuf, sizeof(recbuf), "REC %02u:%02u", (unsigned)(recorder.elapsedSec() / 60), (unsigned)(recorder.elapsedSec() % 60));
        c.drawText(4, 116, recbuf, 1, true);
        c.fillRect(Canvas::W - 8, 116, 5, 5, true);
    } else {
        c.drawText(4, 116, "REC KEY: TOGGLE RECORD", 1, true);
    }
}

void buildWelcomeCanvas(const char* line1, const char* line2, const char* line3) {
    Canvas& c = uiCanvas;
    c.clearWhite();
    c.drawRect(4, 4, Canvas::W - 8, Canvas::H - 8, true, 2);
    c.drawTextCentered(Canvas::W / 2, 26, line1, 3, true);
    c.drawTextCentered(Canvas::W / 2, 62, line2, 2, true);
    c.drawTextCentered(Canvas::W / 2, 96, line3, 2, true);
}

void serviceUiRefresh(uint32_t now, bool forceNow) {
    if (!uiDirty && !pendingFullRefresh) return;
    if (!forceNow && (int32_t)(now - nextUiMs) < 0) return;
    if (pendingFullRefresh) {
        pendingFullRefresh = false;
        uiDirty = false;
        bool loaded = false;
        if (uiMode == UI_PAGES && pageCount > 0 && currentViewPage < pageCount) {
            loaded = loadCachedPage(currentViewPage, uiCanvas.buf);
        }
        if (!loaded) {
            if (uiMode == UI_PAGES) buildWelcomeCanvas("INKMATE", "NO PAGES CACHED", "SYNC PAGES FROM PC");
            else buildPomodoroCanvas();
        }
        epd.displayFull(uiCanvas.buf);
        epd.initPartialLut();
        nextUiMs = now + 900;
        return;
    }
    if (uiMode == UI_PAGES) {
        if (pageCount > 0 && currentViewPage < pageCount) {
            if (loadCachedPage(currentViewPage, uiCanvas.buf)) {
                if (recorder.isRecording()) {
                    // Bottom-left badge in reserved status strip (x 3..81, y H-14..H-2)
                    char rb[24];
                    uint32_t es = recorder.elapsedSec();
                    snprintf(rb, sizeof(rb), "REC %02u:%02u", (unsigned)((es / 60) % 100), (unsigned)(es % 60));
                    uiCanvas.fillRect(3, Canvas::H - 14, 78, 12, true);
                    uiCanvas.drawText(6, Canvas::H - 12, rb, 1, false);
                }
                epd.displayPartial(uiCanvas.buf);
                uiDirty = false;
                nextUiMs = now + 500;
                return;
            }
        }
        buildWelcomeCanvas("INKMATE", "NO PAGES CACHED", "SYNC PAGES FROM PC");
    } else {
        buildPomodoroCanvas();
    }
    epd.displayPartial(uiCanvas.buf);
    uiDirty = false;
    nextUiMs = now + 900; // keep partial refresh gentle on panel
}

// ---------------- Serial protocol TX ----------------
uint8_t txBuf[PROTO_MAX_PAYLOAD + 32];

void sendResponse(uint8_t reqCmd, uint8_t status, const uint8_t* data, size_t n) {
    if (n > PROTO_MAX_PAYLOAD - 1) n = PROTO_MAX_PAYLOAD - 1;
    uint16_t len = (uint16_t)(n + 2); // CMD + status + data
    txBuf[0] = 0xAA; txBuf[1] = 0x55;
    put_u16le(txBuf + 2, len);
    txBuf[4] = (uint8_t)(reqCmd | 0x80);
    txBuf[5] = status;
    if (n > 0 && data) memcpy(txBuf + 6, data, n);
    uint16_t crc = crc16_ccitt_false(txBuf + 4, len);
    put_u16le(txBuf + 4 + len, crc);
    Serial.write(txBuf, (size_t)(4 + len + 2));
}

// ---------------- Safe SD file helpers ----------------
bool isValidWavName(const uint8_t* s, size_t n) {
    if (n < 5 || n > 30) return false;
    for (size_t i = 0; i < n; ++i) {
        char c = (char)s[i];
        bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
        if (!ok) return false;
        if (c == '.' && i + 1 < n && s[i + 1] == '.') return false;
    }
    // must end with .wav (case-insensitive)
    char ext[5] = {(char)s[n-4], (char)s[n-3], (char)s[n-2], (char)s[n-1], 0};
    for (int i = 0; i < 4; ++i) if (ext[i] >= 'A' && ext[i] <= 'Z') ext[i] += 32;
    return strcmp(ext, ".wav") == 0;
}

void makeSdPath(const uint8_t* s, size_t n, char* out, size_t maxOut) {
    snprintf(out, maxOut, "/REC/%.*s", (int)n, (const char*)s);
}

bool isCurrentlyRecordingFile(const char* path) {
    if (!recorder.isRecording()) return false;
    char cur[20];
    recorder.copyCurrentName(cur, sizeof(cur));
    char base[32];
    const char* slash = strrchr(path, '/');
    snprintf(base, sizeof(base), "%s", slash ? slash + 1 : path);
    return strcmp(base, cur) == 0;
}

// ---------------- Command dispatcher ----------------
void dispatchCommand(uint8_t cmd, const uint8_t* p, size_t n) {
    switch (cmd) {
        case CMD_PING: {
            sendResponse(cmd, ST_OK, (const uint8_t*)FW_VERSION, strlen(FW_VERSION));
            return;
        }
        case CMD_GET_STATUS: {
            uint8_t d[52];
            memset(d, 0, sizeof(d));
            uint32_t bmv = (uint32_t)analogReadMilliVolts(PIN_VBAT_ADC) * 2U;
            uint16_t usbMv = (uint16_t)analogReadMilliVolts(PIN_USB_DET);
            put_u16le(d + 0, (uint16_t)(bmv > 65535 ? 65535 : bmv));
            put_u16le(d + 2, usbMv);
            d[4] = (digitalRead(PIN_CHRG_SNS) == LOW) ? 1 : 0;
            d[5] = (digitalRead(PIN_STDBY_SNS) == LOW) ? 1 : 0;
            d[6] = recorder.sdOk() ? 1 : 0;
            d[7] = pomoState;
            put_u32le(d + 8, (uint32_t)recorder.sdFreeMB());
            d[12] = recorder.getState();
            d[13] = pageCount;
            d[14] = currentViewPage;
            d[15] = pomoMinSet;
            put_u32le(d + 16, pomoRemainSec);
            put_u32le(d + 20, recorder.elapsedSec());
            d[24] = epd.isHealthy() ? 1 : 0;
            d[25] = (uint8_t)digitalRead(PIN_SD_CD);
            char nm[17] = {0};
            recorder.copyCurrentName(nm, 17);
            memcpy(d + 26, nm, strlen(nm) > 16 ? 16 : strlen(nm));
            sendResponse(cmd, ST_OK, d, sizeof(d));
            return;
        }
        case CMD_SYNC_TIME: {
            if (n < 4) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            uint32_t unixSec = get_u32le(p);
            struct timeval tv;
            tv.tv_sec = (time_t)unixSec;
            tv.tv_usec = 0;
            settimeofday(&tv, nullptr);
            timeSynced = true;
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_PAGE_BEGIN: {
            if (tmpPageOpen) { tmpPageFile.close(); tmpPageOpen = false; }
            LittleFS.remove("/tmp_pg.bin");
            tmpPageFile = LittleFS.open("/tmp_pg.bin", "w");
            if (!tmpPageFile) { sendResponse(cmd, ST_WRITE_ERR, nullptr, 0); return; }
            tmpPageOpen = true;
            tmpWrittenMax = 0;
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_PAGE_DATA: {
            if (!tmpPageOpen || n < 2) { sendResponse(cmd, ST_WRITE_ERR, nullptr, 0); return; }
            uint16_t off = get_u16le(p);
            size_t dlen = n - 2;
            if ((uint32_t)off + dlen > PAGE_BYTES) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            if (!tmpPageFile.seek(off)) { sendResponse(cmd, ST_WRITE_ERR, nullptr, 0); return; }
            size_t wr = tmpPageFile.write(p + 2, dlen);
            if (wr != dlen) { sendResponse(cmd, ST_WRITE_ERR, nullptr, 0); return; }
            if ((uint32_t)off + (uint32_t)dlen > tmpWrittenMax) tmpWrittenMax = (uint32_t)off + (uint32_t)dlen;
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_PAGE_COMMIT: {
            if (!tmpPageOpen || n < 2) {
                if (tmpPageOpen) { tmpPageFile.close(); tmpPageOpen = false; }
                sendResponse(cmd, ST_WRITE_ERR, nullptr, 0);
                return;
            }
            tmpPageFile.close();
            tmpPageOpen = false;
            uint8_t slot = p[0];
            uint8_t totalValid = p[1];
            if (slot >= MAX_PAGES || totalValid < 1 || totalValid > MAX_PAGES || tmpWrittenMax != PAGE_BYTES) {
                LittleFS.remove("/tmp_pg.bin");
                sendResponse(cmd, ST_BAD_PARAM, nullptr, 0);
                return;
            }
            char dst[16];
            slotPath(slot, dst, sizeof(dst));
            LittleFS.remove(dst);
            if (!LittleFS.rename("/tmp_pg.bin", dst)) {
                LittleFS.remove("/tmp_pg.bin");
                sendResponse(cmd, ST_WRITE_ERR, nullptr, 0);
                return;
            }
            // Also clean slots beyond totalValid so stale pages don't linger in browser
            for (uint8_t s = totalValid; s < MAX_PAGES; ++s) {
                char sp[16]; slotPath(s, sp, sizeof(sp));
                if (LittleFS.exists(sp)) LittleFS.remove(sp);
            }
            savePageCount(totalValid);
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_SHOW_PAGE: {
            if (n < 1 || pageCount == 0 || p[0] >= pageCount) {
                sendResponse(cmd, ST_BAD_PARAM, nullptr, 0);
                return;
            }
            currentViewPage = p[0];
            savePageCount(pageCount); // persist last viewed index
            uiMode = UI_PAGES;
            uiDirty = true;
            nextUiMs = 0;
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_CLEAR_PAGES: {
            if (tmpPageOpen) { tmpPageFile.close(); tmpPageOpen = false; }
            LittleFS.remove("/tmp_pg.bin");
            for (uint8_t s = 0; s < MAX_PAGES; ++s) {
                char sp[16]; slotPath(s, sp, sizeof(sp));
                if (LittleFS.exists(sp)) LittleFS.remove(sp);
            }
            savePageCount(0);
            currentViewPage = 0;
            uiMode = UI_PAGES;
            uiDirty = true;
            nextUiMs = 0;
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_POMODORO: {
            if (n < 1) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            uint8_t act = p[0];
            uint8_t dm = n >= 2 ? p[1] : pomoMinSet;
            if (act == 3 || act == 1 || act == 0) {
                if (dm < 1 || dm > POMO_MAX_MIN) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            }
            pomoAction(act, dm);
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_REC_CONTROL: {
            if (n < 1) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            if (p[0] == 1) {
                bool ok = recorder.startRecording();
                sendResponse(cmd, ok ? ST_OK : ST_SD_NOT_MOUNTED, nullptr, 0);
            } else {
                recorder.stopRecording();
                sendResponse(cmd, ST_OK, nullptr, 0);
            }
            return;
        }
        case CMD_REC_LIST: {
            uint16_t startIdx = n >= 2 ? get_u16le(p) : 0;
            uint8_t want = (n >= 3) ? p[2] : 30;
            if (want == 0 || want > 50) want = 30;
            if (!recorder.sdOk()) {
                recorder.mountSd();
                if (!recorder.sdOk()) { sendResponse(cmd, ST_SD_NOT_MOUNTED, nullptr, 0); return; }
            }
            uint16_t total = 0;
            File root = SD_MMC.open("/REC");
            if (root) {
                File e = root.openNextFile();
                while (e) {
                    if (!e.isDirectory()) {
                        const char* nm = e.name();
                        const char* dot = strrchr(nm, '.');
                        if (dot && (strcasecmp(dot, ".wav") == 0)) total++;
                    }
                    e.close();
                    e = root.openNextFile();
                }
                root.close();
            }
            uint8_t buf[1130];
            uint16_t totalLe = total;
            put_u16le(buf, totalLe);
            buf[2] = 0;
            uint16_t cur = 0;
            uint8_t outCount = 0;
            size_t pos = 3;
            File root2 = SD_MMC.open("/REC");
            if (root2) {
                File e = root2.openNextFile();
                while (e && outCount < want) {
                    if (!e.isDirectory()) {
                        String nm = e.name();
                        const char* dot = strrchr(nm.c_str(), '.');
                        if (dot && strcasecmp(dot, ".wav") == 0) {
                            if (cur >= startIdx) {
                                String bn = nm;
                                int sl = bn.lastIndexOf('/');
                                if (sl >= 0) bn = bn.substring(sl + 1);
                                char line[48];
                                int ln = snprintf(line, sizeof(line), "%s,%lu\r\n", bn.c_str(), (unsigned long)e.size());
                                if (pos + ln < sizeof(buf)) {
                                    memcpy(buf + pos, line, ln);
                                    pos += ln;
                                    outCount++;
                                } else break;
                            }
                            cur++;
                        }
                    }
                    e.close();
                    e = root2.openNextFile();
                }
                root2.close();
            }
            buf[2] = outCount;
            sendResponse(cmd, ST_OK, buf, pos);
            return;
        }
        case CMD_REC_READ: {
            if (n < 7) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            uint32_t off = get_u32le(p);
            uint16_t want = get_u16le(p + 4);
            uint8_t nl = p[6];
            if (n < (size_t)(7 + nl) || nl == 0) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            if (want == 0 || want > 1024) want = 1024;
            if (!isValidWavName(p + 7, nl)) { sendResponse(cmd, ST_INVALID_NAME, nullptr, 0); return; }
            if (!recorder.sdOk()) { sendResponse(cmd, ST_SD_NOT_MOUNTED, nullptr, 0); return; }
            char full[48];
            makeSdPath(p + 7, nl, full, sizeof(full));
            File f = SD_MMC.open(full, FILE_READ);
            if (!f) { sendResponse(cmd, ST_FILE_NOT_FOUND, nullptr, 0); return; }
            uint32_t fsize = (uint32_t)f.size();
            uint16_t rd = 0;
            static uint8_t chunk[1024];
            if (off < fsize) {
                uint32_t rem = fsize - off;
                uint16_t toRead = (rem < want) ? (uint16_t)rem : want;
                f.seek(off);
                rd = (uint16_t)f.read(chunk, toRead);
            }
            f.close();
            uint8_t meta[6];
            put_u32le(meta, fsize);
            put_u16le(meta + 4, rd);
            // send in one response via temp assembly to avoid extra copy buffer (reuse static big buffer)
            uint8_t out[1036];
            memcpy(out, meta, 6);
            memcpy(out + 6, chunk, rd);
            sendResponse(cmd, ST_OK, out, (size_t)(6 + rd));
            return;
        }
        case CMD_REC_DELETE: {
            if (n < 1) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            uint8_t nl = p[0];
            if (nl != n - 1 || !isValidWavName(p + 1, nl)) { sendResponse(cmd, ST_INVALID_NAME, nullptr, 0); return; }
            if (!recorder.sdOk()) { sendResponse(cmd, ST_SD_NOT_MOUNTED, nullptr, 0); return; }
            char full[48]; makeSdPath(p + 1, nl, full, sizeof(full));
            if (isCurrentlyRecordingFile(full)) { sendResponse(cmd, ST_BUSY, nullptr, 0); return; }
            if (!SD_MMC.exists(full)) { sendResponse(cmd, ST_FILE_NOT_FOUND, nullptr, 0); return; }
            bool ok = SD_MMC.remove(full);
            sendResponse(cmd, ok ? ST_OK : ST_WRITE_ERR, nullptr, 0);
            return;
        }
        case CMD_REC_RENAME: {
            if (n < 2) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            uint8_t ol = p[0];
            if (n < (size_t)(1 + ol + 1)) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            const uint8_t* newLPtr = p + 1 + ol;
            uint8_t nw = newLPtr[0];
            const uint8_t* newName = newLPtr + 1;
            if ((size_t)(1 + ol + 1 + nw) != n) { sendResponse(cmd, ST_BAD_PARAM, nullptr, 0); return; }
            if (!isValidWavName(p + 1, ol) || !isValidWavName(newName, nw)) { sendResponse(cmd, ST_INVALID_NAME, nullptr, 0); return; }
            if (!recorder.sdOk()) { sendResponse(cmd, ST_SD_NOT_MOUNTED, nullptr, 0); return; }
            char oldFull[48], newFull[48];
            makeSdPath(p + 1, ol, oldFull, sizeof(oldFull));
            makeSdPath(newName, nw, newFull, sizeof(newFull));
            if (isCurrentlyRecordingFile(oldFull) || isCurrentlyRecordingFile(newFull)) { sendResponse(cmd, ST_BUSY, nullptr, 0); return; }
            if (!SD_MMC.exists(oldFull)) { sendResponse(cmd, ST_FILE_NOT_FOUND, nullptr, 0); return; }
            if (SD_MMC.exists(newFull)) { sendResponse(cmd, ST_NAME_EXISTS, nullptr, 0); return; }
            bool ok = SD_MMC.rename(oldFull, newFull);
            sendResponse(cmd, ok ? ST_OK : ST_WRITE_ERR, nullptr, 0);
            return;
        }
        case CMD_BEEP: {
            uint8_t pat = n >= 1 ? p[0] : 0;
            if (pat == 0) startBeep(BP_SHORT);
            else if (pat == 1) startBeep(BP_DOUBLE);
            else startBeep(BP_TRIPLE);
            sendResponse(cmd, ST_OK, nullptr, 0);
            return;
        }
        case CMD_FULL_REFRESH: {
            sendResponse(cmd, ST_OK, nullptr, 0);
            Serial.flush(); // deliver ACK before blocking e-paper full refresh
            pendingFullRefresh = true;
            return;
        }
        default:
            sendResponse(cmd, ST_BAD_CMD, nullptr, 0);
            return;
    }
}

// ---------------- Non-blocking serial frame parser ----------------
enum RxState : uint8_t { RX_H0, RX_H1, RX_L0, RX_L1, RX_BODY, RX_CRC0, RX_CRC1 };
RxState rxState = RX_H0;
uint8_t rxBody[PROTO_MAX_PAYLOAD + 2];
uint16_t rxLen = 0, rxPos = 0;
uint8_t rxCrcLo = 0;

void feedSerialByte(uint8_t b) {
    lastActivityMs = millis();
    switch (rxState) {
        case RX_H0: if (b == 0xAA) rxState = RX_H1; break;
        case RX_H1:
            if (b == 0x55) rxState = RX_L0;
            else rxState = (b == 0xAA) ? RX_H1 : RX_H0;
            break;
        case RX_L0: rxLen = b; rxState = RX_L1; break;
        case RX_L1: {
            rxLen |= (uint16_t)b << 8;
            if (rxLen < 1 || rxLen > PROTO_MAX_PAYLOAD + 1) { rxState = RX_H0; }
            else { rxPos = 0; rxState = RX_BODY; }
            break;
        }
        case RX_BODY:
            rxBody[rxPos++] = b;
            if (rxPos >= rxLen) rxState = RX_CRC0;
            break;
        case RX_CRC0: rxCrcLo = b; rxState = RX_CRC1; break;
        case RX_CRC1: {
            uint16_t got = (uint16_t)(rxCrcLo | ((uint16_t)b << 8));
            uint16_t calc = crc16_ccitt_false(rxBody, rxLen);
            rxState = RX_H0;
            if (got == calc && rxLen >= 1) {
                dispatchCommand(rxBody[0], rxBody + 1, rxLen - 1);
            }
            // Bad CRC -> drop silently; PC timeout+retransmit handles recovery
            break;
        }
    }
}

// ---------------- Encoder & buttons (polling, debounced) ----------------
uint8_t lastAB = 0;
int8_t encAccum = 0;

struct Button {
    int pin;
    bool rawLast;
    bool stable;       // stable logical state (pressed/released)
    uint32_t changeMs;
    uint32_t pressMs;
    bool longFired;
    bool activeLow;
};

Button knobBtn{PIN_ENC_SW, false, false, 0, 0, false, true};
Button recBtn{PIN_REC_KEY, false, false, 0, 0, false, true};

void onKnobStep(int dir) {
    uint32_t now = millis();
    lastActivityMs = now;
    if (uiMode == UI_PAGES) {
        if (pageCount > 0) {
            int next = (int)currentViewPage + dir;
            while (next < 0) next += pageCount;
            currentViewPage = (uint8_t)(next % pageCount);
            Preferences p;
            if (p.begin("inkmate", false)) { p.putUChar("pgCur", currentViewPage); p.end(); }
            uiDirty = true;
            nextUiMs = now + 120; // debounce fast turns
        }
    } else {
        if (pomoState == POMO_IDLE || pomoState == POMO_FINISHED) {
            int nm = (int)pomoMinSet + dir;
            if (nm < 1) nm = 1;
            if (nm > POMO_MAX_MIN) nm = POMO_MAX_MIN;
            pomoMinSet = (uint8_t)nm;
            pomoRemainSec = (uint32_t)pomoMinSet * 60;
            pomoTotalSec = pomoRemainSec;
            pomoState = POMO_IDLE;
            uiDirty = true;
            nextUiMs = now + 200;
        }
    }
}

void toggleViewMode() {
    if (uiMode == UI_POMO) uiMode = UI_PAGES;
    else uiMode = UI_POMO;
    uiDirty = true;
    nextUiMs = 0;
}

void onKnobShortClick() {
    if (uiMode == UI_PAGES) {
        uiMode = UI_POMO;
        uiDirty = true;
        nextUiMs = 0;
        return;
    }
    // In pomodoro mode
    if (pomoState == POMO_IDLE || pomoState == POMO_FINISHED) pomoAction(1, 0); // start
    else pomoAction(2, 0); // pause / resume toggle
}

uint8_t knobClicks = 0;
uint32_t knobClickDeadline = 0;

// Returns 1 = short click finished, 2 = long press threshold crossed
uint8_t updateButton(Button& b, uint32_t now) {
    bool raw = (digitalRead(b.pin) == LOW); // pressed = true (active low)
    if (raw != b.rawLast) {
        b.rawLast = raw;
        b.changeMs = now;
    }
    if (now - b.changeMs < 25) return 0; // 25ms debounce
    if (raw != b.stable) {
        b.stable = raw;
        if (b.stable) {
            b.pressMs = now;
            b.longFired = false;
        } else {
            if (!b.longFired) return 1; // released as short press
        }
    }
    if (b.stable && !b.longFired && (now - b.pressMs >= 1200)) {
        b.longFired = true;
        return 2;
    }
    return 0;
}

void serviceInputs(uint32_t now) {
    // Rotary quadrature decode every 2ms
    static uint32_t lastEncMs = 0;
    if (now - lastEncMs >= 2) {
        lastEncMs = now;
        uint8_t ab = (uint8_t)(((digitalRead(PIN_ENC_A) & 1) << 1) | (digitalRead(PIN_ENC_B) & 1));
        static const int8_t TBL[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
        int8_t delta = TBL[(lastAB << 2) | ab];
        lastAB = ab;
        encAccum += delta;
        if (encAccum >= 4) { encAccum -= 4; onKnobStep(1); }
        else if (encAccum <= -4) { encAccum += 4; onKnobStep(-1); }
    }

    uint8_t kev = updateButton(knobBtn, now);
    if (kev == 2) {
        knobClicks = 0;
        lastActivityMs = now;
        if (uiMode == UI_POMO) {
            // Long press knob in pomodoro -> reset timer to idle (clear)
            pomoAction(0, 0);
            startBeep(BP_DOUBLE);
        } else {
            // Long press in page browser -> full refresh to clear ghosting
            uiDirty = true;
            pendingFullRefresh = true;
            startBeep(BP_SHORT);
        }
    } else if (kev == 1) {
        lastActivityMs = now;
        knobClicks++;
        knobClickDeadline = now + 350;
    }
    if (knobClicks > 0 && (int32_t)(now - knobClickDeadline) >= 0) {
        uint8_t cnt = knobClicks;
        knobClicks = 0;
        if (cnt >= 2) toggleViewMode();
        else onKnobShortClick();
    }

    uint8_t rev = updateButton(recBtn, now);
    if (rev == 1) {
        // Short press orange REC button -> toggle recording
        lastActivityMs = now;
        if (recorder.isRecording()) recorder.stopRecording();
        else recorder.startRecording();
        uiDirty = true;
        startBeep(BP_SHORT);
    }
}

// ---------------- Arduino entry points ----------------
void setup() {
    WiFi.mode(WIFI_OFF); // Wired-only device: keep RF off to save battery & avoid antenna keepout emissions
    Serial.begin(115200); // UART0 via CH340C on base dock (or USB-to-TTL wired to U0)
    Serial.setRxBufferSize(4096);
    delay(100);
    lastActivityMs = millis();

    pinMode(PIN_BUZ, OUTPUT); digitalWrite(PIN_BUZ, LOW);
    pinMode(PIN_LED_REC, OUTPUT); digitalWrite(PIN_LED_REC, LOW);
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    pinMode(PIN_ENC_SW, INPUT_PULLUP);
    pinMode(PIN_REC_KEY, INPUT_PULLUP);
    pinMode(PIN_CHRG_SNS, INPUT_PULLUP);
    pinMode(PIN_STDBY_SNS, INPUT_PULLUP);
    pinMode(PIN_USB_DET, INPUT);
    pinMode(PIN_VBAT_ADC, INPUT);
    pinMode(PIN_SD_CD, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);
    analogSetPinAttenuation(PIN_USB_DET, ADC_11db);

    lastAB = (uint8_t)(((digitalRead(PIN_ENC_A) & 1) << 1) | (digitalRead(PIN_ENC_B) & 1));
    knobBtn.rawLast = knobBtn.stable = (digitalRead(PIN_ENC_SW) == LOW);
    recBtn.rawLast = recBtn.stable = (digitalRead(PIN_REC_KEY) == LOW);

    LittleFS.begin(true); // internal flash cache partition; format on first use if unformatted
    loadPageMeta();
    uiMode = (pageCount > 0) ? UI_PAGES : UI_POMO; // main page = cached weather/todo bitmap when available

    epd.begin(PIN_EPD_SCK, PIN_EPD_MOSI, PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY);
    recorder.begin();

    if (uiMode == UI_POMO) buildPomodoroCanvas();
    else if (!loadCachedPage(currentViewPage, uiCanvas.buf)) buildPomodoroCanvas();
    epd.displayFull(uiCanvas.buf);
    epd.initPartialLut();
    uiDirty = false;
    nextUiMs = millis() + 1000;

    startBeep(BP_SHORT);
    Serial.printf("[%s] Boot OK. Free heap=%lu\n", FW_VERSION, (unsigned long)ESP.getFreeHeap());
}

void loop() {
    uint32_t now = millis();
    int budget = 512;
    while (Serial.available() > 0 && budget-- > 0) {
        feedSerialByte((uint8_t)Serial.read());
    }
    serviceInputs(now);
    tickPomodoro(now);
    tickBeep(now);

    // Periodic gentle UI updates when pomodoro screen is visible (or after explicit dirty flags)
    if (uiMode == UI_POMO && (uiDirty || pomoState == POMO_RUN)) {
        static uint32_t lastPomoUiMs = 0;
        if (now - lastPomoUiMs >= 1000) {
            lastPomoUiMs = now;
            uiDirty = true;
            serviceUiRefresh(now, false);
        }
    } else if (uiDirty || pendingFullRefresh) {
        serviceUiRefresh(now, false);
    }

    // While recording in cached-page mode, update the bottom-left REC badge every 10s
    if (recorder.isRecording() && uiMode == UI_PAGES && !uiDirty) {
        if (now - lastRecBadgeMs >= 10000) {
            lastRecBadgeMs = now;
            uiDirty = true;
            nextUiMs = 0;
        }
    }

    // Retry SD mount occasionally if not mounted and not recording (CD pin never blocks mount)
    static uint32_t lastSdRetry = 0;
    if (!recorder.sdOk() && !recorder.isRecording() && (now - lastSdRetry > 15000)) {
        lastSdRetry = now;
        recorder.mountSd();
    }

    // Idle low-power: on battery (no USB 5V), not recording, timer not running, no pending UI -> light sleep.
    // E-paper keeps its image without power; pressing REC or knob switch wakes via EXT1 (both active-low).
    bool onBattery = analogReadMilliVolts(PIN_USB_DET) < 2000;
    if (onBattery && !recorder.isRecording() && pomoState != POMO_RUN && !uiDirty && !pendingFullRefresh &&
        Serial.available() == 0 && (uint32_t)(now - lastActivityMs) > IDLE_LIGHT_SLEEP_MS) {
        epd.deepSleep();
        esp_sleep_enable_ext1_wakeup((1ULL << PIN_REC_KEY) | (1ULL << PIN_ENC_SW), ESP_EXT1_WAKEUP_ANY_LOW);
        Serial.flush();
        esp_light_sleep_start();
        esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
        epd.begin(PIN_EPD_SCK, PIN_EPD_MOSI, PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY);
        uiDirty = true;
        nextUiMs = 0;
        serviceUiRefresh(millis(), true);
        lastActivityMs = millis();
    }

    delay(2); // yield to FreeRTOS tasks (audio capture task runs on core 0)
}
