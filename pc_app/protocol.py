"""InkMate serial protocol (CH340C, 115200 8N1).

Wire frame:
  [0] 0xAA  [1] 0x55
  [2..3] LEN uint16 LE (= 1 + payload_len for requests)
  [4] CMD
  [5..] PAYLOAD
  [last 2] CRC16-CCITT-FALSE over (CMD + PAYLOAD), uint16 LE

Reply frame:
  CMD_reply = CMD_req | 0x80, LEN = 2 + data_len (CMD + STATUS + DATA)
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC_H0 = 0xAA
SYNC_H1 = 0x55
MAX_PAYLOAD = 1200

ST_OK = 0
ST_BAD_PARAM = 1
ST_SD_NOT_MOUNTED = 2
ST_FILE_NOT_FOUND = 3
ST_WRITE_ERR = 4
ST_CACHE_FULL = 5
ST_BUSY = 6
ST_BAD_CMD = 7
ST_INVALID_NAME = 8
ST_NAME_EXISTS = 9

STATUS_TEXT = {
    ST_OK: "成功",
    ST_BAD_PARAM: "参数错误",
    ST_SD_NOT_MOUNTED: "未检测到 microSD 卡（或卡未正确挂载）",
    ST_FILE_NOT_FOUND: "文件不存在",
    ST_WRITE_ERR: "存储写入失败",
    ST_CACHE_FULL: "缓存已满",
    ST_BUSY: "设备忙（文件正在录制中）",
    ST_BAD_CMD: "未知命令",
    ST_INVALID_NAME: "文件名不合法（仅限字母数字 _ - . 且以 .wav 结尾）",
    ST_NAME_EXISTS: "同名文件已存在",
}

CMD_PING = 0x01
CMD_GET_STATUS = 0x02
CMD_SYNC_TIME = 0x03

CMD_PAGE_BEGIN = 0x10
CMD_PAGE_DATA = 0x11
CMD_PAGE_COMMIT = 0x12
CMD_SHOW_PAGE = 0x13
CMD_CLEAR_PAGES = 0x14

CMD_POMODORO = 0x20
CMD_REC_CONTROL = 0x21

CMD_REC_LIST = 0x30
CMD_REC_READ = 0x31
CMD_REC_DELETE = 0x32
CMD_REC_RENAME = 0x33

CMD_BEEP = 0x40
CMD_FULL_REFRESH = 0x41

PAGE_W = 296
PAGE_H = 128
PAGE_BYTES = (PAGE_W // 8) * PAGE_H  # 4736
MAX_CACHE_PAGES = 12
MAX_TODOS = 50
POMO_MAX_MIN = 99


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([cmd & 0xFF]) + bytes(payload)
    if not (1 <= len(body) <= MAX_PAYLOAD):
        raise ValueError(f"Frame body length {len(body)} out of range")
    crc = crc16_ccitt_false(body)
    return bytes([SYNC_H0, SYNC_H1]) + struct.pack("<H", len(body)) + body + struct.pack("<H", crc)


class FrameParser:
    """Incremental byte-stream parser; silently drops noise and CRC-bad frames."""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf.extend(data)
        out: list[tuple[int, bytes]] = []
        while True:
            # Find header
            idx = -1
            for i in range(len(self.buf) - 1):
                if self.buf[i] == SYNC_H0 and self.buf[i + 1] == SYNC_H1:
                    idx = i
                    break
            if idx < 0:
                # Keep trailing 0xAA in case it is first sync byte split across chunks
                keep = 1 if (self.buf and self.buf[-1] == SYNC_H0) else 0
                del self.buf[: len(self.buf) - keep]
                return out
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < 4:
                return out
            length = struct.unpack_from("<H", self.buf, 2)[0]
            if length < 1 or length > MAX_PAYLOAD:
                del self.buf[0]
                continue
            total = 4 + length + 2
            if len(self.buf) < total:
                return out
            body = bytes(self.buf[4 : 4 + length])
            (got_crc,) = struct.unpack_from("<H", self.buf, 4 + length)
            del self.buf[:total]
            if crc16_ccitt_false(body) != got_crc:
                continue
            out.append((body[0], body[1:]))


@dataclass
class StatusInfo:
    battery_mv: int
    usb_mv: int
    chrg_low: int
    stdby_low: int
    sd_ok: int
    pomo_state: int
    sd_free_mb: int
    rec_state: int
    page_count: int
    current_page: int
    pomo_min_set: int
    pomo_rem_sec: int
    rec_elapsed_s: int
    epd_ok: int
    cd_level: int
    rec_name: str

    @classmethod
    def from_payload(cls, data: bytes) -> "StatusInfo":
        if len(data) < 42:
            raise ValueError(f"GET_STATUS payload too short: {len(data)}")
        name_raw = bytes(data[26:42]).split(b"\x00", 1)[0]
        return cls(
            battery_mv=struct.unpack_from("<H", data, 0)[0],
            usb_mv=struct.unpack_from("<H", data, 2)[0],
            chrg_low=data[4],
            stdby_low=data[5],
            sd_ok=data[6],
            pomo_state=data[7],
            sd_free_mb=struct.unpack_from("<I", data, 8)[0],
            rec_state=data[12],
            page_count=data[13],
            current_page=data[14],
            pomo_min_set=data[15],
            pomo_rem_sec=struct.unpack_from("<I", data, 16)[0],
            rec_elapsed_s=struct.unpack_from("<I", data, 20)[0],
            epd_ok=data[24],
            cd_level=data[25],
            rec_name=name_raw.decode("ascii", errors="replace"),
        )

    @property
    def on_usb(self) -> bool:
        return self.usb_mv > 2000

    @property
    def battery_percent(self) -> float:
        # Li-ion 3.0V..4.2V rough linear SOC estimate (clamped 0..100)
        return max(0.0, min(100.0, (self.battery_mv - 3300) / (4200 - 3300) * 100.0))

    def summary_text(self) -> str:
        power = "USB/底座供电" if self.on_usb else "电池供电"
        chg = ""
        if self.chrg_low:
            chg = " · 充电中"
        elif self.stdby_low and self.on_usb:
            chg = " · 已充满"
        pomo_names = ["空闲", "倒计时中", "已暂停", "时间到"]
        pomo = pomo_names[self.pomo_state] if 0 <= self.pomo_state < 4 else str(self.pomo_state)
        return (
            f"电池 {self.battery_mv / 1000:.2f} V（约 {self.battery_percent:.0f}%）· {power}{chg}\n"
            f"TF 卡：{'已挂载' if self.sd_ok else '未挂载'} · 剩余约 {self.sd_free_mb} MB\n"
            f"番茄钟：{pomo}（设定 {self.pomo_min_set} 分钟，剩余 {self.pomo_rem_sec // 60:02d}:{self.pomo_rem_sec % 60:02d}）\n"
            f"缓存页：{self.page_count} 页（当前第 {self.current_page + 1 if self.page_count else 0} 页）· "
            f"屏幕驱动：{'正常' if self.epd_ok else 'BUSY 超时告警'}"
        )
