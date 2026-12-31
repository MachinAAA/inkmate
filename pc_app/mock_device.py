"""Pure-Python simulator of the InkMate firmware serial protocol.

Used both by pytest unit tests and by the GUI "演示模拟器" button so the user can
try every page of the software before physical boards arrive.
"""
from __future__ import annotations

import math
import struct
from typing import Callable

from .protocol import (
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
    MAX_CACHE_PAGES,
    PAGE_BYTES,
    ST_BAD_PARAM,
    ST_FILE_NOT_FOUND,
    ST_INVALID_NAME,
    ST_NAME_EXISTS,
    ST_OK,
    ST_SD_NOT_MOUNTED,
    FrameParser,
    pack_frame,
)


def make_dummy_wav(seconds: float = 2.0) -> bytes:
    sr = 16000
    n = int(sr * seconds)
    hdr = b"RIFF" + struct.pack("<I", 36 + n * 2) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, 1, sr, sr * 2, 2, 16) + b"data" + struct.pack("<I", n * 2)
    samples = bytearray()
    for i in range(n):
        v = int(6000 * math.sin(2 * math.pi * 440 * i / sr))
        samples += struct.pack("<h", v)
    return hdr + bytes(samples)


class MockInkMateDevice:
    def __init__(self) -> None:
        self.rx = FrameParser()
        self.tx_buf = bytearray()
        self.sd_ok = True
        self.battery_mv = 3980
        self.usb_mv = 2950
        self.pages: dict[int, bytes] = {}
        self.page_count = 0
        self.current_page = 0
        self.pomo_state = 0
        self.pomo_min = 25
        self.pomo_rem = 25 * 60
        self.recording = False
        self.rec_elapsed = 0
        self.rec_name = b""
        self.tmp = bytearray(PAGE_BYTES)
        self.tmp_written = 0
        self.beep_count = 0
        self.full_refresh_count = 0
        self.synced_ts = 0
        self.files: dict[str, bytes] = {
            "REC_000001.wav": make_dummy_wav(2.0),
            "REC_000002.wav": make_dummy_wav(4.5),
        }
        self.names_order = sorted(self.files.keys())
        self.chars_per_read = 256  # force fragmented stream parsing in tests

    def _reply(self, cmd: int, status: int = ST_OK, data: bytes = b"") -> None:
        self.tx_buf.extend(pack_frame(cmd | 0x80, bytes([status]) + data))

    @staticmethod
    def _valid_name(b: bytes) -> bool:
        try:
            s = b.decode("ascii")
        except Exception:
            return False
        if not (4 < len(s) <= 30) or not s.lower().endswith(".wav"):
            return False
        return all(c.isalnum() or c in "_-." for c in s) and ".." not in s

    def _dispatch(self, cmd: int, p: bytes) -> None:
        if cmd == CMD_PING:
            self._reply(cmd, ST_OK, b"InkMate-1.0")
        elif cmd == CMD_GET_STATUS:
            d = bytearray(52)
            struct.pack_into("<HH", d, 0, self.battery_mv, self.usb_mv)
            d[4] = 1
            d[6] = 1 if self.sd_ok else 0
            d[7] = self.pomo_state
            struct.pack_into("<I", d, 8, 28000)
            d[12] = 2 if self.recording else 0
            d[13] = self.page_count
            d[14] = self.current_page
            d[15] = self.pomo_min
            struct.pack_into("<I", d, 16, self.pomo_rem)
            struct.pack_into("<I", d, 20, self.rec_elapsed)
            d[24] = 1
            nm = self.rec_name[:16].ljust(16, b"\x00")
            d[26:42] = nm
            self._reply(cmd, ST_OK, bytes(d))
        elif cmd == CMD_SYNC_TIME:
            self.synced_ts = struct.unpack_from("<I", p)[0]
            self._reply(cmd)
        elif cmd == CMD_PAGE_BEGIN:
            self.tmp = bytearray(PAGE_BYTES)
            self.tmp_written = 0
            self._reply(cmd)
        elif cmd == CMD_PAGE_DATA:
            off = struct.unpack_from("<H", p, 0)[0]
            chunk = p[2:]
            if off + len(chunk) > PAGE_BYTES:
                self._reply(cmd, ST_BAD_PARAM)
                return
            self.tmp[off : off + len(chunk)] = chunk
            self.tmp_written = max(self.tmp_written, off + len(chunk))
            self._reply(cmd)
        elif cmd == CMD_PAGE_COMMIT:
            slot, total = p[0], p[1]
            if self.tmp_written != PAGE_BYTES or slot >= MAX_CACHE_PAGES or not (1 <= total <= MAX_CACHE_PAGES):
                self._reply(cmd, ST_BAD_PARAM)
                return
            self.pages[slot] = bytes(self.tmp)
            for s in range(total, MAX_CACHE_PAGES):
                self.pages.pop(s, None)
            self.page_count = total
            self._reply(cmd)
        elif cmd == CMD_SHOW_PAGE:
            if not self.page_count or p[0] >= self.page_count:
                self._reply(cmd, ST_BAD_PARAM)
                return
            self.current_page = p[0]
            self._reply(cmd)
        elif cmd == CMD_CLEAR_PAGES:
            self.pages.clear()
            self.page_count = 0
            self.current_page = 0
            self._reply(cmd)
        elif cmd == CMD_POMODORO:
            act = p[0]
            dm = p[1] if len(p) > 1 else self.pomo_min
            if act in (0, 1, 3) and not (1 <= dm <= 99):
                self._reply(cmd, ST_BAD_PARAM)
                return
            if act == 0 or act == 3:
                self.pomo_state = 0
                self.pomo_min = dm or self.pomo_min
                self.pomo_rem = self.pomo_min * 60
            elif act == 1:
                self.pomo_min = dm or self.pomo_min
                self.pomo_state = 1
                if self.pomo_rem <= 0:
                    self.pomo_rem = self.pomo_min * 60
            elif act == 2:
                self.pomo_state = 2 if self.pomo_state == 1 else (1 if self.pomo_state == 2 else 1)
            self._reply(cmd)
        elif cmd == CMD_REC_CONTROL:
            if not self.sd_ok:
                self._reply(cmd, ST_SD_NOT_MOUNTED)
                return
            if p[0] == 1:
                self.recording = True
                self.rec_elapsed = 0
                num = max([int(k[4:10]) for k in self.files if k.startswith("REC_") and k[4:10].isdigit()] + [0]) + 1
                self.rec_name = f"REC_{num:06d}.wav".encode()
            else:
                if self.recording:
                    self.files[self.rec_name.decode()] = make_dummy_wav(max(1.0, self.rec_elapsed))
                    self.names_order = sorted(self.files.keys())
                self.recording = False
            self._reply(cmd)
        elif cmd == CMD_REC_LIST:
            if not self.sd_ok:
                self._reply(cmd, ST_SD_NOT_MOUNTED)
                return
            start = struct.unpack_from("<H", p)[0]
            want = p[2]
            names = [n for n in self.names_order if n.lower().endswith(".wav")]
            sub = names[start : start + want]
            lines = "".join(f"{n},{len(self.files[n])}\r\n" for n in sub).encode()
            out = struct.pack("<HB", len(names), len(sub)) + lines
            self._reply(cmd, ST_OK, out)
        elif cmd == CMD_REC_READ:
            off = struct.unpack_from("<I", p, 0)[0]
            want = struct.unpack_from("<H", p, 4)[0]
            nl = p[6]
            nm = p[7 : 7 + nl].decode("ascii", errors="replace")
            if not self.sd_ok:
                self._reply(cmd, ST_SD_NOT_MOUNTED)
                return
            if nm not in self.files:
                self._reply(cmd, ST_FILE_NOT_FOUND)
                return
            blob = self.files[nm]
            chunk = blob[off : off + min(1024, want)] if off < len(blob) else b""
            self._reply(cmd, ST_OK, struct.pack("<IH", len(blob), len(chunk)) + chunk)
        elif cmd == CMD_REC_DELETE:
            nl = p[0]
            nm = p[1 : 1 + nl].decode("ascii", errors="replace")
            if self.recording and self.rec_name.decode() == nm:
                self._reply(cmd, 6)
            elif nm not in self.files:
                self._reply(cmd, ST_FILE_NOT_FOUND)
            else:
                del self.files[nm]
                self.names_order = sorted(self.files.keys())
                self._reply(cmd)
        elif cmd == CMD_REC_RENAME:
            ol = p[0]
            onm = p[1 : 1 + ol]
            nl = p[1 + ol]
            nnm = p[2 + ol : 2 + ol + nl]
            if not self._valid_name(onm) or not self._valid_name(nnm):
                self._reply(cmd, ST_INVALID_NAME)
                return
            o, n = onm.decode(), nnm.decode()
            if o not in self.files:
                self._reply(cmd, ST_FILE_NOT_FOUND)
            elif n in self.files:
                self._reply(cmd, ST_NAME_EXISTS)
            else:
                self.files[n] = self.files.pop(o)
                self.names_order = sorted(self.files.keys())
                self._reply(cmd)
        elif cmd == CMD_BEEP:
            self.beep_count += 1
            self._reply(cmd)
        elif cmd == CMD_FULL_REFRESH:
            self.full_refresh_count += 1
            self._reply(cmd)
        else:
            self._reply(cmd, 7)


class MockSerial:
    """Drop-in `serial.Serial` replacement that delivers replies in small chunks."""

    def __init__(self, device: MockInkMateDevice | None = None, chunk_size: int = 137) -> None:
        self.dev = device or MockInkMateDevice()
        self.parser = FrameParser()
        self.ready = bytearray()
        self.chunk_size = chunk_size
        self.closed = False

    def write(self, data: bytes) -> int:
        for cmd, payload in self.parser.feed(bytes(data)):
            self.dev._dispatch(cmd, payload)
        self.ready.extend(self.dev.tx_buf)
        self.dev.tx_buf.clear()
        return len(data)

    def read(self, n: int = 1) -> bytes:
        if not self.ready:
            return b""
        take = min(n, self.chunk_size, len(self.ready))
        out = bytes(self.ready[:take])
        del self.ready[:take]
        return out

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        pass

    def close(self) -> None:
        self.closed = True
