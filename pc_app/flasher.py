"""One-click firmware flashing via bundled esptool 4.5.1 + prebuilt ESP32-S3 8MB image."""
from __future__ import annotations

import contextlib
import io
import os
import sys
from pathlib import Path
from typing import Callable

APP_ROOT = Path(__file__).resolve().parent.parent
MERGED_BIN_NAME = "inkmate_merged_8mb.bin"


def bundled_firmware_dir() -> Path:
    if getattr(sys, "frozen", False):
        meipass = Path(getattr(sys, "_MEIPASS", Path(sys.executable).parent))
        cand = meipass / "firmware"
        if (cand / MERGED_BIN_NAME).exists():
            return cand
        # beside exe fallback
        beside = Path(sys.executable).resolve().parent / "firmware"
        if (beside / MERGED_BIN_NAME).exists():
            return beside
    candidates = [
        APP_ROOT / "firmware" / "release",
        Path(sys.executable).resolve().parent / "firmware",
    ]
    for c in candidates:
        if (c / MERGED_BIN_NAME).exists():
            return c
    return APP_ROOT / "firmware" / "release"


def default_firmware_file() -> Path:
    return bundled_firmware_dir() / MERGED_BIN_NAME


def esptool_vendor_root() -> Path:
    if getattr(sys, "frozen", False):
        return Path(getattr(sys, "_MEIPASS", Path(sys.executable).parent))
    return Path(__file__).resolve().parent / "vendor"


def flash_merged_bin(
    port: str,
    bin_path: str | None = None,
    baud: int = 460800,
    log_cb: Callable[[str], None] | None = None,
) -> None:
    """Flash the single merged 8MB image at offset 0x0. Raises RuntimeError on failure."""
    import esptool
    import esptool.loader as loader_mod

    root = esptool_vendor_root()
    stub_dir = root / "esptool" / "targets" / "stub_flasher"
    if stub_dir.is_dir():
        loader_mod.STUBS_DIR = str(stub_dir) + "/"

    bp = Path(bin_path) if bin_path else default_firmware_file()
    if not bp.exists():
        raise FileNotFoundError(f"找不到固件文件：{bp}")

    args = [
        "--chip", "esp32s3",
        "--port", port,
        "--baud", str(baud),
        "--before", "default_reset",
        "--after", "hard_reset",
        "write_flash",
        "-z",
        "--flash_mode", "keep",
        "--flash_freq", "keep",
        "--flash_size", "keep",
        "0x0", str(bp),
    ]

    class _Stream(io.TextIOBase):
        def write(self, s):
            if s and log_cb:
                for line in s.splitlines():
                    if line.strip():
                        log_cb(line)
            return len(s)

        def flush(self):
            pass

        def isatty(self):
            return False

    stream = _Stream()
    if log_cb:
        log_cb(f"开始烧录：端口 {port}，波特率 {baud}，文件 {bp.name}（{bp.stat().st_size} 字节）")
        log_cb("提示：板载 CH340C 自动下载电路会自动拉低 EN/IO0 进入烧录模式，请勿拔线。")

    try:
        with contextlib.redirect_stdout(stream), contextlib.redirect_stderr(stream):
            esptool.main(argv=args)
    except SystemExit as e:
        code = int(e.code) if isinstance(e.code, int) else (0 if e.code is None else 1)
        if code != 0:
            raise RuntimeError(f"esptool 返回退出码 {code}：请检查 USB 线、底座触点与 COM 口是否被占用；若仍失败可手动短接 J_BOOT 的 GND-IO0 后上电重试")
    except Exception as e:
        raise RuntimeError(f"烧录异常：{e}")
    if log_cb:
        log_cb("固件烧录完成！设备已硬复位重启。若首次启动未显示画面，请在“概览”页点“立即同步”或“全刷防残影”。")
