#pragma once
#include <stdint.h>
#include <stddef.h>

// Minimal 1bpp canvas helpers for 296x128 frame (MSB first, 1 = white, 0 = black).
// Zero external font/graphics libraries required.
class Canvas {
public:
    static constexpr int W = 296;
    static constexpr int H = 128;
    static constexpr size_t SIZE = (W / 8) * H;
    uint8_t buf[SIZE];

    void clearWhite();
    void fillBlack();
    void drawPixel(int x, int y, bool black = true);
    void fillRect(int x, int y, int w, int h, bool black = true);
    void drawRect(int x, int y, int w, int h, bool black = true, int thickness = 1);
    void drawChar(int x, int y, char c, int scale = 2, bool black = true);
    void drawText(int x, int y, const char* text, int scale = 2, bool black = true);
    void drawTextCentered(int cx, int y, const char* text, int scale = 2, bool black = true);
    static int textWidth(const char* text, int scale = 2);
    void drawProgressBar(int x, int y, int w, int h, float ratio01);
};
