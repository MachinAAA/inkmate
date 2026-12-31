"""Serial transport and high-level device client (stop-and-wait ACK + 3 retries)."""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Callable, Optional

import serial
from serial.tools import list_ports

from .protocol import (
    MAX_PAYLOAD,
    CMD_BEEP,
    CMD_CLEAR_PAGES,
    CMD_FULL_REFRESH,
    CMD_GET_STATUS,
    CMD_PAGE_BEGIN,
    CMD_PAGE_COMMIT,
    CMD_PAGE_DATA,
    CMD_PING,
    CMD_POMODORO,
    CMD_REC_CONTROL,
    CMD_REC_DELETE,
    CMD_REC_LIST,
    CMD_REC_READ,
    CMD_REC_RENAME,
    CMD_SHOW_PAGE,
    CMD_SYNC_TIME,
    PAGE_BYTES,
    ST_NAME_EXISTS,
    ST_OK,
    ST_SD_NOT_MOUNTED,
    STATUS_TEXT,
    FrameParser,
    StatusInfo,
    crc16_ccitt_false,
    pack_frame,
)

ProgressCb = Optional[Callable[[int, int, str], None]]


class DeviceError(Exception):
    def __init__(self, status: int, msg: str = "") -> None:
        self.status = status
        text = STATUS_TEXT.get(status, f"未知错误码 {status}")
        super().__init__(f"{text}{('：' + msg) if msg else ''}")


@dataclass
class RecFileInfo:
    name: str
    size: int

    @property
    def duration_sec(self) -> int:
        data = max(0, self.size - 44)
        return data // 32000  # 16 kHz * 16 bit mono = 32000 bytes/s

    @property
    def duration_text(self) -> str:
        s = self.duration_sec
        return f"{s // 3600:02d}:{(s % 3600) // 60:02d}:{s % 60:02d}" if s >= 3600 else f"{s // 60:02d}:{s % 60:02d}"


def list_serial_ports() -> list[dict]:
    """Return serial ports sorted with CH340/CH341 and USB-Serial adapters first."""
    items = []
    for p in list_ports.comports():
        hwid_up = (p.hwid or "").upper()
        desc_up = (p.description or "").upper()
        is_ch340 = ("VID_1A86" in hwid_up and ("PID_7523" in hwid_up or "PID_55D4" in hwid_up)) or "CH340" in desc_up or "CH341" in desc_up or "USB-SERIAL" in desc_up
        items.append({
            "port": p.device,
            "description": p.description or "",
            "hwid": p.hwid or "",
            "is_ch340": bool(is_ch340),
        })
    items.sort(key=lambda d: (not d["is_ch340"], d["port"]))
    return items


class InkMateClient:
    """Synchronous client. Must be used from a single worker thread."""

    def __init__(self, ser, is_mock: bool = False, retries: int = 3) -> None:
        self.ser = ser
        self.is_mock = is_mock
        self.retries = retries
        self.parser = FrameParser()
        self.rx_log = bytearray()
        self.closed = False

    @classmethod
    def connect(cls, port: str, baud: int = 115200, timeout: float = 0.25) -> "InkMateClient":
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            write_timeout=3.0,
        )
        try:
            # Avoid toggling DTR/RTS into a reset/download state: CH340 DTR#/RTS# both inactive.
            ser.setDTR(False)
            ser.setRTS(False)
        except Exception:
            pass
        ser.reset_input_buffer()
        client = cls(ser, is_mock=False)
        # Give device a brief moment if opening caused reset (auto-program transistors usually idle).
        ping_ok = False
        for _ in range(3):
            try:
                client.ping()
                ping_ok = True
                break
            except Exception:
                time.sleep(0.2)
        if not ping_ok:
            ser.close()
            raise DeviceError(-1, "串口已打开但设备无应答：请确认设备已上电（左拨动开关拨到 ON）、已放回底座并插好 USB 线")
        return client

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            try:
                self.ser.close()
            except Exception:
                pass

    def send_command(self, cmd: int, payload: bytes = b"", timeout: float = 2.0) -> bytes:
        """Send request and wait for CMD|0x80 reply. Retries on timeout/CRC mismatch."""
        frame = pack_frame(cmd, payload)
        last_err = ""
        for attempt in range(self.retries):
            self.ser.write(frame)
            try:
                self.ser.flush()
            except Exception:
                pass
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                chunk = self.ser.read(256)
                if chunk:
                    frames = self.parser.feed(chunk)
                    for rcmd, rbody in frames:
                        if rcmd == (cmd | 0x80):
                            if not rbody:
                                last_err = "空回复帧"
                                continue
                            status = rbody[0]
                            data = bytes(rbody[1:])
                            if status != ST_OK:
                                raise DeviceError(status)
                            return data
                        # Unrelated unsolicited/wrong reply -> ignore until deadline
                elif self.is_mock:
                    # Mock serial responds synchronously on write; avoid busy-wait spin
                    time.sleep(0.001)
            last_err = "等待应答超时"
        raise DeviceError(-1, f"{last_err}（命令 0x{cmd:02X}，重试 {self.retries} 次均失败）")

    def ping(self) -> str:
        data = self.send_command(CMD_PING, timeout=1.2)
        return data.decode("utf-8", errors="replace").strip()

    def get_status(self) -> StatusInfo:
        return StatusInfo.from_payload(self.send_command(CMD_GET_STATUS))

    def sync_time(self, unix_ts: Optional[int] = None) -> None:
        ts = int(time.time()) if unix_ts is None else int(unix_ts)
        self.send_command(CMD_SYNC_TIME, struct.pack("<I", ts & 0xFFFFFFFF))

    def push_pages(
        self,
        pages: list[bytes],
        show_slot: int = 0,
        progress: ProgressCb = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> int:
        """Upload 1..12 1bpp pages (4736 B each) to LittleFS and show `show_slot`."""
        if not (1 <= len(pages) <= 12):
            raise ValueError("推送页数必须在 1..12 之间")
        for p in pages:
            if len(p) != PAGE_BYTES:
                raise ValueError(f"每页必须严格 {PAGE_BYTES} 字节，收到 {len(p)}")

        total_chunks = sum((len(p) + 1023) // 1024 for p in pages)
        done_chunks = 0
        sent_pages = 0
        for slot, page in enumerate(pages):
            if cancel_check and cancel_check():
                raise InterruptedError("用户取消了页面推送")
            self.send_command(CMD_PAGE_BEGIN, bytes([len(pages), 0xFF]))
            for off in range(0, PAGE_BYTES, 1024):
                if cancel_check and cancel_check():
                    raise InterruptedError("用户取消了页面推送")
                chunk = page[off : off + 1024]
                self.send_command(CMD_PAGE_DATA, struct.pack("<H", off) + chunk, timeout=3.0)
                done_chunks += 1
                if progress:
                    progress(done_chunks, total_chunks, f"正在写入第 {slot + 1}/{len(pages)} 页…")
            self.send_command(CMD_PAGE_COMMIT, bytes([slot, len(pages)]))
            sent_pages += 1
        # Remove stale higher slots via a final commit semantics already handled by firmware on each commit;
        # if pageCount shrank, commit with total_valid = len(pages) cleans slots >= len(pages) on last commit.
        self.send_command(CMD_SHOW_PAGE, bytes([max(0, min(show_slot, len(pages) - 1))]))
        return sent_pages

    def clear_pages(self) -> None:
        self.send_command(CMD_CLEAR_PAGES)

    def show_page(self, slot: int) -> None:
        self.send_command(CMD_SHOW_PAGE, bytes([slot & 0xFF]))

    def pomodoro(self, action: int, duration_min: int = 25) -> None:
        if not (0 <= int(duration_min) <= 255):
            raise ValueError("番茄钟分钟参数超出字节范围")
        # Firmware validates 1..99 for actions 0/1/3 and replies ST_BAD_PARAM otherwise.
        self.send_command(CMD_POMODORO, bytes([int(action) & 0xFF, int(duration_min) & 0xFF]))

    def rec_control(self, start: bool) -> None:
        self.send_command(CMD_REC_CONTROL, bytes([1 if start else 0]), timeout=4.0)

    def rec_list(self, progress: ProgressCb = None) -> list[RecFileInfo]:
        files: list[RecFileInfo] = []
        start_idx = 0
        total_expected: Optional[int] = None
        while True:
            data = self.send_command(CMD_REC_LIST, struct.pack("<HB", start_idx, 24), timeout=4.0)
            if len(data) < 3:
                raise DeviceError(-1, "录音列表回复格式异常")
            total = struct.unpack_from("<H", data, 0)[0]
            count = data[2]
            total_expected = total
            raw_text = data[3:].decode("utf-8", errors="replace")
            parsed = 0
            for line in raw_text.splitlines():
                line = line.strip()
                if not line or "," not in line:
                    continue
                nm, sz = line.rsplit(",", 1)
                try:
                    size = int(sz.strip())
                except ValueError:
                    continue
                files.append(RecFileInfo(name=nm.strip(), size=size))
                parsed += 1
            if progress:
                progress(len(files), max(1, total), f"正在读取卡内录音列表（{len(files)}/{total}）…")
            if count == 0 or parsed == 0 or len(files) >= total:
                break
            start_idx = len(files)
            if start_idx > 5000:
                break
        return files

    def rec_read(
        self,
        name: str,
        dest_path: str,
        progress: ProgressCb = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> int:
        name_b = name.encode("ascii")
        if not name_b or len(name_b) > 30:
            raise ValueError("文件名长度超出协议范围")
        offset = 0
        total = None
        with open(dest_path, "wb") as f:
            while True:
                if cancel_check and cancel_check():
                    raise InterruptedError("用户取消了录音下载")
                want = 1024
                payload = struct.pack("<IHB", offset, want, len(name_b)) + name_b
                data = self.send_command(CMD_REC_READ, payload, timeout=4.0)
                if len(data) < 6:
                    raise DeviceError(-1, "录音分片回复格式异常")
                total_size, read_len = struct.unpack_from("<IH", data, 0)
                total = total_size
                chunk = data[6 : 6 + read_len]
                if read_len == 0 or offset >= total_size:
                    break
                f.write(chunk)
                offset += len(chunk)
                if progress:
                    progress(min(offset, total_size), max(1, total_size), f"正在传输 {name}")
        return offset

    def rec_delete(self, name: str) -> None:
        nb = name.encode("ascii")
        self.send_command(CMD_REC_DELETE, bytes([len(nb)]) + nb)

    def rec_rename(self, old_name: str, new_name: str) -> None:
        ob = old_name.encode("ascii")
        nb = new_name.encode("ascii")
        if len(ob) + len(nb) + 2 > MAX_PAYLOAD:
            raise ValueError("文件名过长")
        self.send_command(CMD_REC_RENAME, bytes([len(ob)]) + ob + bytes([len(nb)]) + nb)

    def beep(self, pattern: int = 0) -> None:
        self.send_command(CMD_BEEP, bytes([pattern & 0xFF]))

    def full_refresh(self) -> None:
        self.send_command(CMD_FULL_REFRESH, timeout=4.0)
