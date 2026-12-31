#pragma once
#include <stdint.h>
#include <stddef.h>

// SSD1680 V2 2.9" 296x128 1bpp e-paper driver (Waveshare V2 compatible command/LUT sequence).
// Framebuffer convention: 296x128/8 = 4736 bytes, MSB first, 1 = white, 0 = black.
// Matches Pillow Image.new('1').tobytes() byte format 1:1.
class EpdSsd1680 {
public:
    static constexpr int W = 296;
    static constexpr int H = 128;
    static constexpr size_t BUF_SIZE = (W / 8) * H; // 37 * 128 = 4736

    bool begin(int sck, int mosi, int cs, int dc, int rst, int busy);
    void hardwareReset();
    void initBase();            // base init sequence (restores OTP full waveform mode)
    void initPartialLut();      // load official partial LUT (153B) + VCOM etc. + 0x22 0xC0 prepare

    bool displayFull(const uint8_t* buf, const uint8_t* baseBuf = nullptr); // full refresh 0x22 0xC7, resets partial counter
    bool displayPartial(const uint8_t* buf, const uint8_t* prevBuf = nullptr); // partial refresh 0x22 0x0F, auto full every 25
    void deepSleep();            // 0x10 0x01
    bool isHealthy() const { return _healthy; }

private:
    int _cs = 10, _dc = 9, _rst = 8, _busy = 7, _mosi = 11, _sck = 12;
    bool _healthy = true;
    bool _lutPartialLoaded = false;
    uint8_t _partialCount = 0;
    uint8_t _prevFrame[BUF_SIZE];
    bool _prevValid = false;

    void sendCmd(uint8_t cmd);
    void sendData(uint8_t d);
    void sendDataBulk(const uint8_t* data, size_t n);
    bool waitBusy(uint32_t timeoutMs = 8000);
    void setMemoryArea(int x0, int y0, int x1, int y1);
    void setMemoryPointer(int x, int y);
    void writeRamCmd(uint8_t cmd, const uint8_t* data, size_t n);
};
