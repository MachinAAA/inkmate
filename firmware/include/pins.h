#pragma once
// Frozen GPIO map from hardware/inkmate_params.py (ESP32-S3-WROOM-1-N8R8)
// Do not change without updating PCB schematic & KiCad netlist together.

// E-paper SSD1680 V2 296x128 SPI (3.3V logic)
static constexpr int PIN_EPD_MOSI = 11;
static constexpr int PIN_EPD_SCK  = 12;
static constexpr int PIN_EPD_CS   = 10;
static constexpr int PIN_EPD_DC   = 9;
static constexpr int PIN_EPD_RST  = 8;
static constexpr int PIN_EPD_BUSY = 7;

// microSD SD_MMC 1-bit mode (external 10k pull-ups on CMD, D0, CD on PCB)
static constexpr int PIN_SD_CLK = 13;
static constexpr int PIN_SD_CMD = 14;
static constexpr int PIN_SD_D0  = 15;
static constexpr int PIN_SD_CD  = 21; // card detect reference only; NEVER blocks SD_MMC mount

// INMP441 I2S digital microphone
static constexpr int PIN_MIC_SCK = 4;
static constexpr int PIN_MIC_WS  = 5;
static constexpr int PIN_MIC_SD  = 6;

// EC11 rotary encoder (10k pull-up + 10nF to GND on A/B/SW)
static constexpr int PIN_ENC_A  = 17;
static constexpr int PIN_ENC_B  = 18;
static constexpr int PIN_ENC_SW = 2;

// Orange record button & status LEDs & active buzzer
static constexpr int PIN_REC_KEY  = 47; // active LOW, 10k pull-up + 10nF
static constexpr int PIN_LED_REC  = 48; // HIGH = red LED on (through 330R to LED anode)
static constexpr int PIN_BUZ      = 38; // active buzzer via 1k to Q5 NPN base -> HIGH = buzz

// Status sense pins
static constexpr int PIN_CHRG_SNS  = 39; // TP4056 CHRG open-drain: LOW = charging
static constexpr int PIN_STDBY_SNS = 40; // TP4056 STDBY open-drain: LOW = full/standby (when on USB power)
static constexpr int PIN_USB_DET   = 41; // 5V_IN via 47k/68k divider (~2.96V at 5V) + 100nF
static constexpr int PIN_VBAT_ADC  = 1;  // VBAT via 100k/100k divider + 100nF -> multiply mV by 2

// Reserved test pads (no internal pull requested; leave free)
static constexpr int PIN_TP_IO16 = 16;
static constexpr int PIN_TP_IO42 = 42;
