import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtWidgets import QApplication, QMessageBox

from pc_app.main_window import MainWindow
from pc_app.store import AppStore


@pytest.fixture()
def app():
    a = QApplication.instance() or QApplication([])
    # Avoid modal dialogs blocking offscreen smoke test
    orig_warn = QMessageBox.warning
    orig_info = QMessageBox.information
    QMessageBox.warning = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Ok)
    QMessageBox.information = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    yield a
    QMessageBox.warning = orig_warn
    QMessageBox.information = orig_info


def pump(ms: int = 300):
    app = QApplication.instance()
    t0 = time.time()
    while (time.time() - t0) * 1000 < ms:
        app.processEvents()
        time.sleep(0.02)


def test_mainwindow_mock_full_flow(tmp_path, app):
    store = AppStore(tmp_path)
    store.settings["auto_push_todos"] = False
    store.settings["minimize_to_tray"] = False
    win = MainWindow(store)
    win.show()
    try:
        # Connect built-in simulator
        win._connect_mock()
        for _ in range(50):
            pump(100)
            if win.connected and not win._busy:
                break
        assert win.connected, "Should connect to mock simulator"
        pump(600)

        # Add todos and preview
        win.ed_new_todo.setText("测试待办：写硬件焊接指南")
        win._add_todo_from_input()
        assert len(store.todos) == 1
        assert len(win.preview_pages) == 1

        # Manual sync (uses cached weather or fallback if network unavailable -> patch weather job)
        win.current_weather = __import__("pc_app.weather", fromlist=["WeatherInfo"]).WeatherInfo(city="北京", text="晴", icon_kind="sunny", temp_c=20)
        win._do_sync(fetch_weather=False, push=True, silent=True)
        for _ in range(80):
            pump(100)
            if not win._busy:
                break
        assert win.last_status is not None and win.last_status.page_count == 1

        # Todo CRUD
        win.tbl_todos.setCurrentCell(0, 2)
        win._move_todo(1)  # only 1 item, stays 0
        win._star_sort_top()

        # Recording list, rename, export via mock
        win._refresh_rec_list()
        for _ in range(60):
            pump(100)
            if not win._busy:
                break
        assert win.tbl_recs.rowCount() >= 2
        win.ed_export_dir.setText(str(tmp_path / "exports"))
        win._export_all_recs()
        for _ in range(200):
            pump(100)
            if not win._busy:
                break
        exported = list((tmp_path / "exports").rglob("*.wav"))
        assert len(exported) >= 2

        # Pomodoro commands
        win._pomo_cmd(1)
        pump(300)
        win._pomo_cmd(2)
        pump(300)

        # Disconnect
        win._toggle_connect()
        pump(300)
        assert not win.connected
    finally:
        win._force_quit = True
        win.close()
