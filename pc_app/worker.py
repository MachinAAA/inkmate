"""Background QThread worker owning the serial connection (all I/O stays on one thread)."""
from __future__ import annotations

from typing import Any, Callable

from PySide6.QtCore import QObject, Qt, Signal, Slot

from . import flasher
from .mock_device import MockInkMateDevice, MockSerial
from .transport import InkMateClient


class DeviceWorker(QObject):
    runRequested = Signal(str, object)
    jobStarted = Signal(str)
    jobDone = Signal(str, object, str)
    progress = Signal(int, int, str)
    flashLog = Signal(str)
    connChanged = Signal(bool, str)

    def __init__(self) -> None:
        super().__init__()
        self.client: InkMateClient | None = None
        self.is_mock = False
        self.port = ""
        self.runRequested.connect(self._execute, Qt.ConnectionType.QueuedConnection)

    def close_client(self) -> None:
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass
            self.client = None
        self.is_mock = False
        self.port = ""

    @Slot(str, object)
    def _execute(self, job_id: str, fn: Callable[["DeviceWorker"], Any]) -> None:
        self.jobStarted.emit(job_id)
        try:
            res = fn(self)
            self.jobDone.emit(job_id, res, "")
        except Exception as e:
            self.jobDone.emit(job_id, None, str(e))

    def require_client(self) -> InkMateClient:
        if self.client is None:
            raise RuntimeError("设备尚未连接：请先点击右上角“连接设备”")
        return self.client

    # --- Connection jobs ---
    def do_connect(self, port: str) -> dict[str, Any]:
        self.close_client()
        client = InkMateClient.connect(port, baud=115200)
        ver = client.ping()
        client.sync_time()
        self.client = client
        self.is_mock = False
        self.port = port
        st = client.get_status()
        self.connChanged.emit(True, f"{port} · {ver}")
        return {"version": ver, "status": st, "label": f"{port} · {ver}"}

    def do_connect_mock(self) -> dict[str, Any]:
        self.close_client()
        ser = MockSerial(MockInkMateDevice(), chunk_size=113)
        client = InkMateClient(ser, is_mock=True)
        ver = client.ping()
        self.client = client
        self.is_mock = True
        self.port = "MOCK"
        st = client.get_status()
        self.connChanged.emit(True, "内置演示模拟器（无硬件测试）")
        return {"version": ver, "status": st, "label": "演示模拟器"}

    def do_disconnect(self) -> str:
        self.close_client()
        self.connChanged.emit(False, "")
        return "已断开连接"

    # --- Operations ---
    def do_sync_pages(self, weather, todos: list, battery_pct: float, show_slot: int, push: bool = True) -> dict:
        from .renderer import render_pages

        client = self.require_client()
        client.sync_time()
        pages = render_pages(weather, todos, battery_pct)
        if push:
            client.push_pages(
                pages,
                show_slot=min(max(0, show_slot), len(pages) - 1),
                progress=lambda d, t, m: self.progress.emit(d, t, m),
            )
        st = client.get_status()
        return {"pages": pages, "status": st, "weather": weather}

    def do_flash(self, port: str, bin_path: str | None, baud: int) -> str:
        self.close_client()
        self.connChanged.emit(False, "")
        flasher.flash_merged_bin(port, bin_path, baud, log_cb=self.flashLog.emit)
        return "固件烧录完成"
