#include "epd_driver.h"
#include <Arduino.h>
#include <SPI.h>
#include <string.h>

static const uint8_t WF_PARTIAL_2IN9[153] = {
    0x0,0x40,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x80,0x80,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x40,0x40,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x80,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0A,0x0,0x0,0x0,0x0,0x0,0x2,0x1,0x0,0x0,0x0,0x0,
    0x0,0x0,0x1,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,0x0,
    0x22,0x22,0x22,0x22,0x22,0x22,0x0,0x0,0x0
};

bool EpdSsd1680::begin(int sck, int mosi, int cs, int dc, int rst, int busy) {
    _sck = sck; _mosi = mosi; _cs = cs; _dc = dc; _rst = rst; _busy = busy;
    pinMode(_cs, OUTPUT); digitalWrite(_cs, HIGH);
    pinMode(_dc, OUTPUT);
    pinMode(_rst, OUTPUT);
    pinMode(_busy, INPUT);
    SPI.begin(_sck, -1, _mosi, _cs);
    SPI.setFrequency(4000000); // 4 MHz stable for hand-soldered long-ish header wires
    SPI.setDataMode(SPI_MODE0);
    SPI.setBitOrder(MSBFIRST);
    _partialCount = 0;
    _lutPartialLoaded = false;
    _prevValid = false;
    memset(_prevFrame, 0xFF, sizeof(_prevFrame));
    initBase();
    return _healthy;
}

void EpdSsd1680::hardwareReset() {
    digitalWrite(_rst, HIGH); delay(20);
    digitalWrite(_rst, LOW);  delay(5);
    digitalWrite(_rst, HIGH); delay(20);
}

bool EpdSsd1680::waitBusy(uint32_t timeoutMs) {
    uint32_t t0 = millis();
    while (digitalRead(_busy) == HIGH) { // SSD1680: BUSY = HIGH means busy
        delay(5);
        if (millis() - t0 > timeoutMs) {
            _healthy = false;
            Serial.println("[EPD] WARN: BUSY timeout (check FPC connection / pin map)");
            return false;
        }
    }
    return true;
}

void EpdSsd1680::sendCmd(uint8_t cmd) {
    digitalWrite(_cs, LOW);
    digitalWrite(_dc, LOW);
    SPI.transfer(cmd);
    digitalWrite(_cs, HIGH);
}

void EpdSsd1680::sendData(uint8_t d) {
    digitalWrite(_cs, LOW);
    digitalWrite(_dc, HIGH);
    SPI.transfer(d);
    digitalWrite(_cs, HIGH);
}

void EpdSsd1680::sendDataBulk(const uint8_t* data, size_t n) {
    digitalWrite(_cs, LOW);
    digitalWrite(_dc, HIGH);
    for (size_t i = 0; i < n; ++i) SPI.transfer(data[i]);
    digitalWrite(_cs, HIGH);
}

void EpdSsd1680::setMemoryArea(int x0, int y0, int x1, int y1) {
    sendCmd(0x44); // RAM X address range in byte units
    sendData((uint8_t)((x0 >> 3) & 0xFF));
    sendData((uint8_t)((x1 >> 3) & 0xFF));
    sendCmd(0x45); // RAM Y address range (LSB, MSB)
    sendData((uint8_t)(y0 & 0xFF)); sendData((uint8_t)((y0 >> 8) & 0xFF));
    sendData((uint8_t)(y1 & 0xFF)); sendData((uint8_t)((y1 >> 8) & 0xFF));
}

void EpdSsd1680::setMemoryPointer(int x, int y) {
    sendCmd(0x4E); sendData((uint8_t)((x >> 3) & 0xFF));
    sendCmd(0x4F); sendData((uint8_t)(y & 0xFF)); sendData((uint8_t)((y >> 8) & 0xFF));
    waitBusy(2000);
}

void EpdSsd1680::initBase() {
    _lutPartialLoaded = false;
    hardwareReset();
    waitBusy(8000);
    sendCmd(0x12); // SWRESET
    waitBusy(8000);
    sendCmd(0x01); sendData(0x27); sendData(0x01); sendData(0x00); // driver output control: 0x0127 = 295 (296 scan lines - 1), per V2 ref
    sendCmd(0x11); sendData(0x03); // data entry mode X+, Y+
    setMemoryArea(0, 0, W - 1, H - 1);
    sendCmd(0x21); sendData(0x00); sendData(0x80); // display update control
    setMemoryPointer(0, 0);
    sendCmd(0x3C); sendData(0x05); // border waveform LUT
}

void EpdSsd1680::initPartialLut() {
    hardwareReset();
    waitBusy(8000);
    sendCmd(0x12);
    waitBusy(8000);
    sendCmd(0x01); sendData(0x27); sendData(0x01); sendData(0x00);
    sendCmd(0x11); sendData(0x03);
    setMemoryArea(0, 0, W - 1, H - 1);
    setMemoryPointer(0, 0);
    sendCmd(0x32); // write LUT register: first 153 bytes
    sendDataBulk(WF_PARTIAL_2IN9, 153);
    waitBusy(2000);
    sendCmd(0x37); // VCOM & waveform control 9 bytes per Waveshare V2 partial
    const uint8_t vcom[9] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00};
    sendDataBulk(vcom, 9);
    sendCmd(0x3C); sendData(0x80); // border waveform for partial
    sendCmd(0x22); sendData(0xC0); // activate partial display control + load temp/sensor LUT settings
    sendCmd(0x20);
    waitBusy(5000);
    _lutPartialLoaded = true;
    _partialCount = 0;
}

void EpdSsd1680::writeRamCmd(uint8_t cmd, const uint8_t* data, size_t n) {
    setMemoryArea(0, 0, W - 1, H - 1);
    setMemoryPointer(0, 0);
    sendCmd(cmd);
    sendDataBulk(data, n);
}

bool EpdSsd1680::displayFull(const uint8_t* buf, const uint8_t* baseBuf) {
    // Re-init base to restore OTP full waveform after host partial LUT uploads
    initBase();
    writeRamCmd(0x24, buf, BUF_SIZE);
    if (baseBuf) writeRamCmd(0x26, baseBuf, BUF_SIZE);
    else writeRamCmd(0x26, buf, BUF_SIZE); // new == old on reset for clean full refresh
    sendCmd(0x22); sendData(0xC7); // full update sequence
    sendCmd(0x20);
    waitBusy(10000);
    memcpy(_prevFrame, buf, BUF_SIZE);
    _prevValid = true;
    _partialCount = 0;
    _lutPartialLoaded = false; // next partial call must reload partial LUT
    return _healthy;
}

bool EpdSsd1680::displayPartial(const uint8_t* buf, const uint8_t* prevBuf) {
    if (_partialCount >= 25 || !_lutPartialLoaded) {
        // Every 25 partial refreshes (or right after full/base) do a clean full refresh to clear ghosting
        displayFull(buf, prevBuf ? prevBuf : _prevFrame);
        initPartialLut(); // preload partial settings ready for subsequent updates without flashing immediately
        memcpy(_prevFrame, buf, BUF_SIZE);
        _prevValid = true;
        return _healthy;
    }
    if (!_prevValid) memcpy(_prevFrame, prevBuf ? prevBuf : buf, BUF_SIZE);
    writeRamCmd(0x26, _prevFrame, BUF_SIZE);
    writeRamCmd(0x24, buf, BUF_SIZE);
    sendCmd(0x22); sendData(0x0F); // partial display update sequence
    sendCmd(0x20);
    waitBusy(6000);
    memcpy(_prevFrame, buf, BUF_SIZE);
    _prevValid = true;
    _partialCount++;
    return _healthy;
}

void EpdSsd1680::deepSleep() {
    sendCmd(0x10); sendData(0x01);
    delay(50);
}
