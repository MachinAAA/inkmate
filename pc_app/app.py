"""Application entry point (GUI event loop, high-DPI, clean shutdown)."""
from __future__ import annotations

import multiprocessing
import sys

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from . import APP_NAME
from .main_window import MainWindow, make_app_icon
from .store import AppStore


def main(argv: list[str] | None = None) -> int:
    multiprocessing.freeze_support()
    args = argv if argv is not None else sys.argv
    QApplication.setApplicationName("InkMate")
    QApplication.setOrganizationName("InkMate")
    if "--self-test" in args:
        # Headless resource self-check for packaged exe verification:
        # writes JSON report to path after --self-test and exits 0 on success.
        import json
        from pathlib import Path as _P
        from . import flasher as _fl
        from .protocol import crc16_ccitt_false as _crc
        from .renderer import render_pages as _rp
        from .transport import list_serial_ports as _lsp
        from .weather import WeatherInfo as _WI

        out_path = args[args.index("--self-test") + 1] if len(args) > args.index("--self-test") + 1 else "self_test.json"
        report: dict = {}
        ok = True
        try:
            fw = _fl.default_firmware_file()
            report["firmware_path"] = str(fw)
            report["firmware_exists"] = fw.exists()
            if not fw.exists():
                ok = False
            root = _fl.esptool_vendor_root()
            stub_json = root / "esptool" / "targets" / "stub_flasher" / "stub_flasher_32s3.json"
            report["esptool_stub_json"] = str(stub_json)
            report["esptool_stub_exists"] = stub_json.exists()
            if not stub_json.exists():
                ok = False
            import esptool
            import esptool.loader as _ldr
            _ldr.STUBS_DIR = str(stub_json.parent) + "/"
            report["esptool_version"] = getattr(esptool, "__version__", "unknown")
            pages = _rp(_WI(city="测试", text="晴", icon_kind="sunny", temp_c=22), [{"text": "自检", "done": False, "star": True}])
            report["render_bytes"] = [len(p) for p in pages]
            if len(pages[0]) != 4736:
                ok = False
            report["crc_ok"] = (_crc(b"123456789") == 0x29B1)
            ok = ok and report["crc_ok"]
            report["serial_ports_count"] = len(_lsp())
        except Exception as e:
            ok = False
            report["exception"] = repr(e)
        report["ok"] = ok
        _P(out_path).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        return 0 if ok else 1

    app = QApplication(args)
    app.setApplicationDisplayName(APP_NAME)
    app.setWindowIcon(make_app_icon())
    app.setQuitOnLastWindowClosed(False)  # keep running in system tray if enabled

    store = AppStore()
    win = MainWindow(store)
    # Optional --demo flag to immediately connect the built-in simulator (used in automated tests/demo).
    if "--demo" in args:
        win._connect_mock()
    win.show()
    code = app.exec()
    win._cleanup_on_exit()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
