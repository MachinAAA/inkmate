#pragma once
#include <stdint.h>
#include <stddef.h>

// ============================================================================
// InkMate CH340C serial protocol (115200 baud, 8N1). No unsolicited TX from device.
// Wire frame:
//   [0] 0xAA  [1] 0x55
//   [2..3] LEN (uint16 LE) = 1 (CMD) + payload_len, range [1, 1201]
//   [4] CMD (uint8)
//   [5 .. 5+payload_len-1] PAYLOAD
//   [last 2] CRC16-CCITT-FALSE (uint16 LE, init 0xFFFF, poly 0x1021, non-reflected, xorout 0)
//            computed over the (CMD + PAYLOAD) bytes ONLY (not header/LEN).
// Reply frame from device:
//   CMD_reply = CMD_req | 0x80
//   PAYLOAD_reply = [status_u8] + [data...]
//     status = 0 OK; non-zero = error code (see below).
// Stop-and-wait ACK on PC: send one frame, wait for matching CMD|0x80 within timeout,
// retry up to 3 times on timeout/CRC mismatch. CRC-bad frames are dropped silently.
// ============================================================================

static constexpr uint16_t PROTO_MAX_PAYLOAD = 1200;
static constexpr uint8_t ST_OK = 0;
static constexpr uint8_t ST_BAD_PARAM = 1;
static constexpr uint8_t ST_SD_NOT_MOUNTED = 2;
static constexpr uint8_t ST_FILE_NOT_FOUND = 3;
static constexpr uint8_t ST_WRITE_ERR = 4;
static constexpr uint8_t ST_CACHE_FULL = 5;
static constexpr uint8_t ST_BUSY = 6;
static constexpr uint8_t ST_BAD_CMD = 7;
static constexpr uint8_t ST_INVALID_NAME = 8;
static constexpr uint8_t ST_NAME_EXISTS = 9;

// Fixed 52-byte GET_STATUS reply payload AFTER the leading status_u8 byte:
//   0..1   battery_mv      u16 LE (analogReadMilliVolts(IO1) * 2)
//   2..3   usb_det_mv      u16 LE (voltage measured at IO41 pin)
//   4      chrg_low        u8 (1 if TP4056 CHRG pin is LOW = actively charging)
//   5      stdby_low       u8 (1 if TP4056 STDBY pin is LOW = battery full / standby)
//   6      sd_ok           u8 (1 = microSD mounted & usable)
//   7      pomo_state      u8 (0=idle, 1=running, 2=paused, 3=finished)
//   8..11  sd_free_mb      u32 LE
//   12     rec_state       u8 (0=idle, 1=starting, 2=recording, 3=error)
//   13     page_count      u8 (valid cached LittleFS pages)
//   14     current_page    u8 (currently viewed cached page index)
//   15     pomo_min_set    u8 (selected pomodoro duration in minutes)
//   16..19 pomo_rem_sec    u32 LE
//   20..23 rec_elapsed_s   u32 LE (session elapsed seconds)
//   24     epd_ok          u8 (1 = BUSY timing healthy)
//   25     cd_level        u8 (raw SD card-detect pin level, reference only)
//   26..41 rec_name        char[16] (null-padded ASCII current/last WAV filename)
//   42..51 reserved        10 zero bytes

// Command IDs (requests from PC)
enum CmdId : uint8_t {
    CMD_PING        = 0x01, // -> "InkMate/1.0" version string
    CMD_GET_STATUS  = 0x02, // -> packed status struct (see pack_status in main.cpp)
    CMD_SYNC_TIME   = 0x03, // payload: uint32 LE unix epoch seconds -> settimeofday

    // Bitmap page cache (LittleFS), each page = 296*128/8 = 4736 bytes (MSB first, 1=white, 0=black)
    CMD_PAGE_BEGIN  = 0x10, // payload: page_count_u8, show_slot_u8 (0xFF = do not switch view) -> prepare begin session
    CMD_PAGE_DATA   = 0x11, // payload: offset_u16 LE, data[1..1024] -> append/write sequential bytes into LittleFS tmp file
    CMD_PAGE_COMMIT = 0x12, // payload: slot_u8, total_valid_slots_u8 (1..12) -> rename tmp file into /pg_XX.bin, update metadata
    CMD_SHOW_PAGE   = 0x13, // payload: slot_u8 -> show cached slot on e-paper now (also flips local view mode to page browser)
    CMD_CLEAR_PAGES = 0x14, // no payload -> delete cached page files, reset page count to 0, draw welcome page

    // Pomodoro control (local beeps on finish; NEVER auto-enters break loop)
    CMD_POMODORO    = 0x20, // payload: action_u8 (0=stop to idle, 1=start or resume, 2=pause, 3=set duration), duration_min_u8 (1..120 for action 1/3)

    // Recording control & SD file transfer
    CMD_REC_CONTROL = 0x21, // payload: action_u8 (0=stop recording, 1=start recording)
    CMD_REC_LIST    = 0x30, // payload: start_idx_u16 LE, max_count_u8 -> data: total_u16 LE, count_u8, lines "name,size\r\n"
    CMD_REC_READ    = 0x31, // payload: offset_u32 LE, want_u16 LE (1..1024), name_len_u8, name[] -> data: total_size_u32 LE, read_len_u16 LE, bytes[]
    CMD_REC_DELETE  = 0x32, // payload: name_len_u8, name[]
    CMD_REC_RENAME  = 0x33, // payload: old_len_u8, old[], new_len_u8, new[] (new name must end in .wav, safe chars)

    // Misc utilities
    CMD_BEEP        = 0x40, // payload: beep_pattern_u8 (0=single short, 1=double, 2=triple long)
    CMD_FULL_REFRESH = 0x41 // force full refresh of current e-paper buffer now
};

inline uint16_t crc16_ccitt_false(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

inline void put_u16le(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
inline void put_u32le(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF); p[3] = (uint8_t)((v >> 24) & 0xFF);
}
inline uint16_t get_u16le(const uint8_t* p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
inline uint32_t get_u32le(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
