"""Main PySide6 desktop window for InkMate 墨伴 (bright warm-cream light theme)."""
from __future__ import annotations

import datetime as dt
import os
import subprocess
import sys
import threading
import uuid
from pathlib import Path

from PIL import Image
from PySide6.QtCore import QThread, QTimer, QUrl, Qt
from PySide6.QtGui import QAction, QCloseEvent, QColor, QDesktopServices, QIcon, QImage, QPixmap
from PySide6.QtMultimedia import QAudioOutput, QMediaPlayer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSlider,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QSystemTrayIcon,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from . import APP_NAME, WINDOW_TITLE, __version__
from .flasher import default_firmware_file
from .protocol import MAX_CACHE_PAGES, MAX_TODOS, PAGE_BYTES, ST_SD_NOT_MOUNTED
from .renderer import bitmap_to_preview_image, render_pages
from .store import AppStore, get_autostart_enabled, set_autostart_enabled
from .transport import DeviceError, RecFileInfo, list_serial_ports
from .weather import WeatherInfo, WeatherClient
from .worker import DeviceWorker

LIGHT_QSS = """
QMainWindow, QWidget { background-color: #FAF8F4; color: #2E2C29; font-family: "Microsoft YaHei", "微软雅黑"; font-size: 13px; }
QGroupBox { background-color: #FFFFFF; border: 1px solid #E6E1D7; border-radius: 10px; margin-top: 12px; padding-top: 14px; font-weight: bold; }
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; color: #6A6259; }
QPushButton, QToolButton { background-color: #FFFFFF; border: 1px solid #DDD6CB; border-radius: 6px; padding: 5px 12px; min-height: 22px; font-weight: normal; }
QPushButton:hover, QToolButton:hover { background-color: #F4EFE6; border-color: #D8CFC0; }
QPushButton:pressed { background-color: #EBE4D8; }
QPushButton:disabled { color: #AAA49C; background-color: #F3F1ED; border-color: #E8E4DC; }
QPushButton#primary { background-color: #E6833B; color: white; border-color: #E6833B; font-weight: bold; }
QPushButton#primary:hover { background-color: #D9772E; }
QPushButton#accentOrange { background-color: #FFF3E8; color: #B85812; border-color: #F2B27D; font-weight: bold; }
QLineEdit, QComboBox, QPlainTextEdit { background-color: #FFFFFF; border: 1px solid #DCD5CA; border-radius: 6px; padding: 4px 8px; font-weight: normal; }
QLineEdit:focus, QSpinBox:focus, QComboBox:focus { border-color: #E6833B; }
QTabWidget::pane { border: 1px solid #E6E1D7; border-radius: 10px; background-color: #FAF8F4; top: -1px; }
QTabBar::tab { background: #F2EEE7; border: 1px solid #E6E1D7; border-bottom: none; padding: 8px 18px; margin-right: 4px; border-top-left-radius: 8px; border-top-right-radius: 8px; color: #5D564E; }
QTabBar::tab:selected { background: #FFFFFF; color: #B85812; font-weight: bold; border-top: 2px solid #E6833B; }
QTableWidget { background-color: #FFFFFF; alternate-background-color: #FBF9F5; border: 1px solid #E6E1D7; border-radius: 8px; gridline-color: #F0ECE4; }
QHeaderView::section { background-color: #F5F1EA; border: none; border-bottom: 1px solid #E6E1D7; padding: 6px; font-weight: bold; color: #5D564E; }
QProgressBar { border: 1px solid #DDD6CB; border-radius: 5px; text-align: center; background: #FFFFFF; max-height: 14px; font-size: 11px; font-weight: normal; }
QProgressBar::chunk { background-color: #E6833B; border-radius: 4px; }
QPlainTextEdit#flashLog { font-family: Consolas, monospace; font-size: 12px; background: #FCFBF9; }
QToolTip { background-color: #FFFDF8; color: #333; border: 1px solid #DDD; }
"""


def make_app_icon() -> QIcon:
    img = Image.new("RGBA", (64, 64), (0, 0, 0, 0))
    from PIL import ImageDraw

    d = ImageDraw.Draw(img)
    d.rounded_rectangle([4, 4, 60, 60], radius=14, fill=(255, 250, 243, 255), outline=(230, 131, 59, 255), width=3)
    d.rectangle([12, 12, 52, 38], fill=(40, 38, 35, 255))
    d.rectangle([16, 16, 46, 19], fill=(255, 255, 255, 255))
    d.rectangle([16, 23, 40, 26], fill=(255, 255, 255, 255))
    d.rectangle([16, 30, 32, 33], fill=(255, 255, 255, 255))
    d.ellipse([42, 42, 56, 56], fill=(230, 131, 59, 255))
    rgba = img.convert("RGBA")
    data = rgba.tobytes("raw", "RGBA")
    qimg = QImage(data, 64, 64, QImage.Format.Format_RGBA8888).copy()
    return QIcon(QPixmap.fromImage(qimg))


class MainWindow(QMainWindow):
    def __init__(self, store: AppStore | None = None) -> None:
        super().__init__()
        self.store = store or AppStore()
        self.setWindowTitle(WINDOW_TITLE)
        self.setMinimumSize(1040, 720)
        self.resize(1180, 800)
        self.setStyleSheet(LIGHT_QSS)
        self.setWindowIcon(make_app_icon())

        self.weather_client = WeatherClient()
        self.current_weather: WeatherInfo | None = None
        cw = self.store.settings.get("cached_weather") or {}
        if cw:
            try:
                self.current_weather = WeatherInfo.from_dict(cw)
            except Exception:
                self.current_weather = None

        self.preview_pages: list[bytes] = []
        self.connected = False
        self.conn_label = ""
        self.last_status = None
        self._busy = False
        self._active_job = ""
        self._job_handlers: dict[str, object] = {}
        self._todo_loading = False
        self._cancel_event = threading.Event()
        self._force_quit = False

        # Worker thread
        self.worker_thread = QThread(self)
        self.worker = DeviceWorker()
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.start()
        self.worker.jobStarted.connect(self._on_job_started)
        self.worker.jobDone.connect(self._on_job_done)
        self.worker.progress.connect(self._on_progress)
        self.worker.flashLog.connect(self._append_flash_log)
        self.worker.connChanged.connect(self._on_conn_changed)

        # Audio player
        self.audio_out = QAudioOutput(self)
        self.audio_out.setVolume(0.8)
        self.player = QMediaPlayer(self)
        self.player.setAudioOutput(self.audio_out)
        self.player.positionChanged.connect(self._on_play_pos)
        self.player.durationChanged.connect(self._on_play_dur)
        self.player.playbackStateChanged.connect(self._on_play_state)
        self._play_slider_drag = False

        self._build_ui()
        self._build_tray()
        self._reload_ports()
        self._load_settings_to_widgets()
        self.refresh_todo_table()
        self.rebuild_preview(use_cached_pages=False)

        # Timers
        self.status_timer = QTimer(self)
        self.status_timer.setInterval(4000)
        self.status_timer.timeout.connect(self._poll_status)
        self.status_timer.start()

        self.sync_timer = QTimer(self)
        self.sync_timer.setInterval(int(self.store.settings.get("sync_interval_min", 30)) * 60 * 1000)
        self.sync_timer.timeout.connect(self._auto_sync_tick)
        self.sync_timer.start()

        self.todo_push_timer = QTimer(self)
        self.todo_push_timer.setSingleShot(True)
        self.todo_push_timer.setInterval(1500)
        self.todo_push_timer.timeout.connect(self._auto_push_todos_now)

        self.preview_weather_timer = None

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(8)

        # Top connection bar
        top = QGroupBox("设备连接（底座 Type-C 有线通讯）")
        hb = QHBoxLayout(top)
        self.lbl_conn_dot = QLabel("● 未连接")
        self.lbl_conn_dot.setStyleSheet("color:#8A837A; font-weight:bold;")
        hb.addWidget(self.lbl_conn_dot)
        hb.addWidget(QLabel("串口:"))
        self.cb_ports = QComboBox()
        self.cb_ports.setMinimumWidth(250)
        hb.addWidget(self.cb_ports, 1)
        btn_refresh_ports = QPushButton("刷新")
        btn_refresh_ports.clicked.connect(self._reload_ports)
        hb.addWidget(btn_refresh_ports)
        self.btn_connect = QPushButton("连接设备")
        self.btn_connect.setObjectName("primary")
        self.btn_connect.clicked.connect(self._toggle_connect)
        hb.addWidget(self.btn_connect)
        self.btn_mock = QPushButton("演示模拟器（无硬件体验）")
        self.btn_mock.clicked.connect(self._connect_mock)
        hb.addWidget(self.btn_mock)
        root.addWidget(top)

        # Status strip
        self.lbl_status_line = QLabel("设备状态：未连接。可先用“演示模拟器”体验全部功能。")
        self.lbl_status_line.setWordWrap(True)
        self.lbl_status_line.setStyleSheet("color:#4E4842; padding:2px 4px;")
        root.addWidget(self.lbl_status_line)

        self.tabs = QTabWidget()
        root.addWidget(self.tabs, 1)

        self.tabs.addTab(self._build_tab_overview(), "概览与同步")
        self.tabs.addTab(self._build_tab_todos(), "待办事项")
        self.tabs.addTab(self._build_tab_records(), "录音管理")
        self.tabs.addTab(self._build_tab_settings(), "设置与固件烧录")

        # Bottom progress + status bar
        bottom = QHBoxLayout()
        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress.setVisible(False)
        bottom.addWidget(self.progress, 1)
        self.btn_cancel = QPushButton("取消传输")
        self.btn_cancel.setVisible(False)
        self.btn_cancel.clicked.connect(self._cancel_current)
        bottom.addWidget(self.btn_cancel)
        root.addLayout(bottom)
        self.setStatusBar(QStatusBar(self))
        self.statusBar().showMessage("就绪 · 墨伴 InkMate 浅色桌面控制端")

    def _build_tab_overview(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        split = QSplitter(Qt.Orientation.Horizontal)
        lay.addWidget(split)

        # Left: e-paper preview
        left_box = QGroupBox("墨水屏画面预览（296×128 实时渲染）")
        lv = QVBoxLayout(left_box)
        self.lbl_preview = QLabel()
        self.lbl_preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_preview.setStyleSheet("background:#FFFFFF; border:1px dashed #D5CEC3; border-radius:8px; padding:10px;")
        self.lbl_preview.setMinimumSize(620, 300)
        lv.addWidget(self.lbl_preview, 1)

        ph = QHBoxLayout()
        ph.addWidget(QLabel("预览页码:"))
        self.sp_preview_page = QSpinBox()
        self.sp_preview_page.setRange(1, 1)
        self.sp_preview_page.valueChanged.connect(self._update_preview_label)
        ph.addWidget(self.sp_preview_page)
        self.btn_show_preview_on_dev = QPushButton("在墨水屏显示此页")
        self.btn_show_preview_on_dev.clicked.connect(self._show_preview_page_on_device)
        ph.addWidget(self.btn_show_preview_on_dev)
        self.btn_full_refresh = QPushButton("全刷防残影")
        self.btn_full_refresh.clicked.connect(self._full_refresh_screen)
        ph.addWidget(self.btn_full_refresh)
        self.btn_beep = QPushButton("蜂鸣测试")
        self.btn_beep.clicked.connect(lambda: self._submit("beep", lambda w: w.require_client().beep(1) or "已发送蜂鸣指令"))
        ph.addWidget(self.btn_beep)
        lv.addLayout(ph)
        split.addWidget(left_box)

        # Right column
        right = QWidget()
        rv = QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)

        wbox = QGroupBox("天气、日期与自动同步")
        wf = QVBoxLayout(wbox)
        self.lbl_weather_big = QLabel("天气：尚未获取")
        self.lbl_weather_big.setStyleSheet("font-size:16px; font-weight:bold; color:#2E2C29;")
        self.lbl_weather_sub = QLabel("提示：在“设置与固件烧录”填入和风天气 Key 与城市；也可用 Open-Meteo 免 Key 测试。")
        self.lbl_weather_sub.setWordWrap(True)
        self.lbl_weather_sub.setStyleSheet("color:#6A6259; font-weight:normal;")
        wf.addWidget(self.lbl_weather_big)
        wf.addWidget(self.lbl_weather_sub)

        wb1 = QHBoxLayout()
        self.btn_sync_now = QPushButton("立即同步到墨水屏（天气+时间+待办）")
        self.btn_sync_now.setObjectName("primary")
        self.btn_sync_now.clicked.connect(self._manual_sync)
        wb1.addWidget(self.btn_sync_now)
        self.btn_fetch_weather = QPushButton("仅抓取天气预览")
        self.btn_fetch_weather.clicked.connect(self._fetch_weather_only)
        wb1.addWidget(self.btn_fetch_weather)
        self.btn_clear_cache = QPushButton("清空设备缓存页")
        self.btn_clear_cache.clicked.connect(self._clear_pages)
        wb1.addWidget(self.btn_clear_cache)
        wf.addLayout(wb1)

        opts = QHBoxLayout()
        self.chk_auto_sync = QCheckBox("自动定时同步（需设备连接）")
        self.chk_auto_sync.toggled.connect(self._save_quick_opts)
        self.sp_sync_min = QSpinBox()
        self.sp_sync_min.setRange(5, 240)
        self.sp_sync_min.setSuffix(" 分钟")
        self.sp_sync_min.valueChanged.connect(self._save_quick_opts)
        self.chk_auto_push = QCheckBox("待办变更后自动推送")
        self.chk_auto_push.toggled.connect(self._save_quick_opts)
        opts.addWidget(self.chk_auto_sync)
        opts.addWidget(self.sp_sync_min)
        opts.addWidget(self.chk_auto_push)
        opts.addStretch(1)
        wf.addLayout(opts)
        rv.addWidget(wbox)

        # Pomodoro
        pbox = QGroupBox("番茄钟远程控制（也可直接用机身旋钮）")
        pv = QVBoxLayout(pbox)
        ph = QHBoxLayout()
        ph.addWidget(QLabel("时长:"))
        self.sp_pomo_min = QSpinBox()
        self.sp_pomo_min.setRange(1, 99)
        self.sp_pomo_min.setValue(25)
        self.sp_pomo_min.setSuffix(" 分钟")
        ph.addWidget(self.sp_pomo_min)
        b_start = QPushButton("开始 / 继续")
        b_start.setObjectName("accentOrange")
        b_start.clicked.connect(lambda: self._pomo_cmd(1))
        ph.addWidget(b_start)
        b_pause = QPushButton("暂停 / 恢复")
        b_pause.clicked.connect(lambda: self._pomo_cmd(2))
        ph.addWidget(b_pause)
        b_stop = QPushButton("停止清零")
        b_stop.clicked.connect(lambda: self._pomo_cmd(0))
        ph.addWidget(b_stop)
        ph.addStretch(1)
        pv.addLayout(ph)
        self.lbl_pomo_state = QLabel("本机提示：旋钮旋转调分钟（1~99），短按开始/暂停，双击切换缓存页，番茄钟界面长按旋钮清零。")
        self.lbl_pomo_state.setWordWrap(True)
        self.lbl_pomo_state.setStyleSheet("color:#6A6259;")
        pv.addWidget(self.lbl_pomo_state)
        rv.addWidget(pbox)

        # Local tips
        tips = QGroupBox("脱离底座后的本地功能")
        tv = QVBoxLayout(tips)
        tl = QLabel(
            "• 缓存的天气/待办页保存在设备 Flash，拔掉底座后依然可拧旋钮翻看；\n"
            "• 正面右上角橙色录音键：短按开始录音、再短按停止保存 WAV 到 TF 卡，红灯亮表示正在录音；\n"
            "• 拿起超过 3 分钟且未录音、无计时任务时自动低功耗休眠，墨水屏画面保持不变。"
        )
        tl.setWordWrap(True)
        tv.addWidget(tl)
        rv.addWidget(tips)
        rv.addStretch(1)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        return w

    def _build_tab_todos(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)

        add_box = QGroupBox(f"添加待办（最多 {MAX_TODOS} 条；★星标高亮加粗）")
        ah = QHBoxLayout(add_box)
        self.ed_new_todo = QLineEdit()
        self.ed_new_todo.setPlaceholderText("输入待办事项，回车快速添加，例如：提交季度总结报告")
        self.ed_new_todo.returnPressed.connect(self._add_todo_from_input)
        self.chk_new_star = QCheckBox("星标优先")
        ah.addWidget(self.ed_new_todo, 1)
        ah.addWidget(self.chk_new_star)
        btn_add = QPushButton("添加待办")
        btn_add.setObjectName("primary")
        btn_add.clicked.connect(self._add_todo_from_input)
        ah.addWidget(btn_add)
        lay.addWidget(add_box)

        self.tbl_todos = QTableWidget(0, 3)
        self.tbl_todos.setHorizontalHeaderLabels(["完成", "星标", "待办内容（双击编辑）"])
        self.tbl_todos.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_todos.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_todos.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        self.tbl_todos.verticalHeader().setVisible(False)
        self.tbl_todos.setAlternatingRowColors(True)
        self.tbl_todos.itemChanged.connect(self._on_todo_item_changed)
        lay.addWidget(self.tbl_todos, 1)

        bh = QHBoxLayout()
        self.lbl_todo_count = QLabel("0 / 50")
        bh.addWidget(self.lbl_todo_count)
        for label, fn in (
            ("上移 ↑", lambda: self._move_todo(-1)),
            ("下移 ↓", lambda: self._move_todo(1)),
            ("星标置顶", self._star_sort_top),
            ("删除选中", self._delete_selected_todo),
            ("清除已完成", self._clear_done_todos),
            ("立即推送待办到设备", self._manual_sync),
        ):
            b = QPushButton(label)
            b.clicked.connect(fn)
            bh.addWidget(b)
        bh.addStretch(1)
        lay.addLayout(bh)
        return w

    def _build_tab_records(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)

        rec_bar = QGroupBox("TF 卡录音文件（16kHz / 16bit / 单声道 WAV，序号递增绝不覆盖）")
        rv = QVBoxLayout(rec_bar)
        b1 = QHBoxLayout()
        for text, fn in (
            ("刷新列表", self._refresh_rec_list),
            ("开始 / 停止录音", self._toggle_recording),
            ("导出选中到电脑", self._export_selected_recs),
            ("导出全部录音", self._export_all_recs),
            ("下载并播放选中", self._download_and_play_selected),
            ("重命名卡内文件", self._rename_rec),
            ("删除卡内文件", self._delete_rec),
        ):
            b = QPushButton(text)
            b.clicked.connect(fn)
            b1.addWidget(b)
        b1.addStretch(1)
        rv.addLayout(b1)

        b2 = QHBoxLayout()
        b2.addWidget(QLabel("导出根目录:"))
        self.ed_export_dir = QLineEdit(self.store.settings.get("export_dir") or str(Path.home() / "Documents" / "InkMate录音"))
        self.ed_export_dir.editingFinished.connect(self._save_export_dir)
        b2.addWidget(self.ed_export_dir, 1)
        b_browse = QPushButton("浏览…")
        b_browse.clicked.connect(self._browse_export_dir)
        b2.addWidget(b_browse)
        b_open = QPushButton("打开导出文件夹")
        b_open.clicked.connect(self._open_export_folder)
        b2.addWidget(b_open)
        b_sd_copy = QPushButton("从读卡器文件夹归类导入…")
        b_sd_copy.setToolTip("大批量录音建议直接拔卡用读卡器读取（秒级完成），再点此按钮按真实日期归类")
        b_sd_copy.clicked.connect(self._import_from_folder)
        b2.addWidget(b_sd_copy)
        rv.addLayout(b2)

        self.lbl_speed_note = QLabel(
            "说明：串口走底座 USB 转串口（115200bps），有效速度约 8~10 KB/s，1 分钟录音约 1.9 MB（传输约 3.5 分钟），适合单条导出；大量导出请拔 TF 卡用读卡器。"
        )
        self.lbl_speed_note.setWordWrap(True)
        self.lbl_speed_note.setStyleSheet("color:#8A5A2B;")
        rv.addWidget(self.lbl_speed_note)
        lay.addWidget(rec_bar)

        self.tbl_recs = QTableWidget(0, 4)
        self.tbl_recs.setHorizontalHeaderLabels(["选择", "卡内文件名", "时长", "大小"])
        self.tbl_recs.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_recs.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        self.tbl_recs.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_recs.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_recs.verticalHeader().setVisible(False)
        self.tbl_recs.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_recs.itemDoubleClicked.connect(lambda _it: self._download_and_play_selected())
        lay.addWidget(self.tbl_recs, 1)

        # Player panel
        pbox = QGroupBox("内置音频播放器")
        pv = QVBoxLayout(pbox)
        ph = QHBoxLayout()
        self.btn_play_pause = QPushButton("播放 / 暂停")
        self.btn_play_pause.clicked.connect(self._toggle_play)
        b_stop = QPushButton("停止")
        b_stop.clicked.connect(self.player.stop)
        b_local = QPushButton("播放本地 WAV…")
        b_local.clicked.connect(self._open_local_wav)
        self.sld_pos = QSlider(Qt.Orientation.Horizontal)
        self.sld_pos.sliderPressed.connect(lambda: setattr(self, "_play_slider_drag", True))
        self.sld_pos.sliderReleased.connect(self._seek_released)
        self.lbl_play_time = QLabel("00:00 / 00:00")
        self.sld_vol = QSlider(Qt.Orientation.Horizontal)
        self.sld_vol.setRange(0, 100)
        self.sld_vol.setValue(80)
        self.sld_vol.setMaximumWidth(100)
        self.sld_vol.valueChanged.connect(lambda v: self.audio_out.setVolume(v / 100.0))
        ph.addWidget(self.btn_play_pause)
        ph.addWidget(b_stop)
        ph.addWidget(b_local)
        ph.addWidget(self.sld_pos, 1)
        ph.addWidget(self.lbl_play_time)
        ph.addWidget(QLabel("音量"))
        ph.addWidget(self.sld_vol)
        pv.addLayout(ph)
        self.lbl_now_playing = QLabel("未播放文件")
        self.lbl_now_playing.setStyleSheet("color:#6A6259;")
        pv.addWidget(self.lbl_now_playing)
        lay.addWidget(pbox)
        return w

    def _build_tab_settings(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        split = QSplitter(Qt.Orientation.Horizontal)
        lay.addWidget(split)

        # Left column: weather settings & app behavior
        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)

        wb = QGroupBox("天气数据源（和风天气推荐；Open-Meteo 免 Key 备用）")
        wf = QFormLayout(wb)
        self.cb_provider = QComboBox()
        self.cb_provider.addItem("和风天气 QWeather（免费 Key）", "qweather")
        self.cb_provider.addItem("Open-Meteo（免注册 Key，备用测试）", "openmeteo")
        wf.addRow("数据源:", self.cb_provider)
        kw_row = QHBoxLayout()
        self.ed_qkey = QLineEdit()
        self.ed_qkey.setEchoMode(QLineEdit.EchoMode.Password)
        self.ed_qkey.setPlaceholderText("填入和风天气控制台创建的 Web API Key")
        btn_show_key = QPushButton("显示/隐藏")
        btn_show_key.clicked.connect(lambda: self.ed_qkey.setEchoMode(QLineEdit.EchoMode.Normal if self.ed_qkey.echoMode() == QLineEdit.EchoMode.Password else QLineEdit.EchoMode.Password))
        kw_row.addWidget(self.ed_qkey, 1)
        kw_row.addWidget(btn_show_key)
        wf.addRow("API Key:", kw_row)
        self.ed_qhost = QLineEdit("https://devapi.qweather.com")
        self.ed_qhost.setToolTip("2024 年后新创建的和风项目可能需要在控制台“API Host”查看专属域名，形如 https://xxxx.re.qweatherapi.com")
        wf.addRow("API Host:", self.ed_qhost)
        self.ed_city = QLineEdit("北京")
        wf.addRow("城市名称:", self.ed_city)
        self.ed_loc_id = QLineEdit()
        self.ed_loc_id.setPlaceholderText("可选，如 101010100（填了可跳过城市名搜索）")
        wf.addRow("LocationID:", self.ed_loc_id)
        hb = QHBoxLayout()
        b_save = QPushButton("保存全部设置")
        b_save.setObjectName("primary")
        b_save.clicked.connect(self._save_all_settings)
        b_test = QPushButton("测试天气接口")
        b_test.clicked.connect(self._test_weather_settings)
        b_doc = QPushButton("和风免费 Key 申请说明")
        b_doc.clicked.connect(self._show_qweather_help)
        hb.addWidget(b_save)
        hb.addWidget(b_test)
        hb.addWidget(b_doc)
        wf.addRow(hb)
        ll.addWidget(wb)

        ab = QGroupBox("软件行为与录音导出")
        af = QFormLayout(ab)
        self.chk_autostart = QCheckBox("开机自动启动墨伴（默认关闭，随时可取消）")
        self.chk_autostart.toggled.connect(self._on_autostart_toggled)
        af.addRow(self.chk_autostart)
        self.chk_tray = QCheckBox("点击关闭按钮时最小化到右下角系统托盘")
        self.chk_tray.toggled.connect(self._save_quick_opts)
        af.addRow(self.chk_tray)
        ll.addWidget(ab)
        ll.addStretch(1)
        split.addWidget(left)

        # Right column: flashing & driver
        right = QWidget()
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        fb = QGroupBox("固件一键烧录 / 升级（通过底座 Type-C，无需命令行）")
        fv = QVBoxLayout(fb)
        self.lbl_fw_file = QLabel(f"内置固件：{default_firmware_file()}")
        self.lbl_fw_file.setWordWrap(True)
        fv.addWidget(self.lbl_fw_file)
        fhb = QHBoxLayout()
        self.btn_choose_fw = QPushButton("选择自定义 .bin…")
        self.btn_choose_fw.clicked.connect(self._choose_fw_file)
        self.custom_fw_path = ""
        self.btn_flash = QPushButton("一键烧录固件（默认合并包）")
        self.btn_flash.setObjectName("accentOrange")
        self.btn_flash.clicked.connect(self._start_flash)
        fhb.addWidget(self.btn_choose_fw)
        fhb.addWidget(self.btn_flash)
        fhb.addStretch(1)
        fv.addLayout(fhb)
        warn = QLabel(
            "注意：① 请确认机身左侧电源拨动开关已打开、4 个背面触点与底座顶针对齐吸合；\n"
            "② 烧录时本软件会自动断开串口供 esptool 使用；烧录过程请勿拔线；\n"
            "③ 若自动进入下载模式失败，可用镊子短暂短接主板 J_BOOT 排针的 GND 与 IO0 再点烧录。"
        )
        warn.setWordWrap(True)
        warn.setStyleSheet("color:#8A5A2B;")
        fv.addWidget(warn)
        self.flash_log = QPlainTextEdit()
        self.flash_log.setObjectName("flashLog")
        self.flash_log.setReadOnly(True)
        self.flash_log.setMinimumHeight(150)
        fv.addWidget(self.flash_log, 1)
        rl.addWidget(fb, 1)

        db = QGroupBox("CH340C USB 转串口驱动说明")
        dv = QVBoxLayout(db)
        dt = QLabel(
            "• 若插上底座 USB 后“设备管理器 → 端口(COM 和 LPT)”中出现 USB-SERIAL CH340 (COMx)，说明驱动已就绪。\n"
            "• 若显示黄色感叹号或未识别，请点击下方按钮下载官方 CH341SER 驱动并安装，重启软件后点“刷新”。"
        )
        dt.setWordWrap(True)
        dv.addWidget(dt)
        b_drv = QPushButton("打开沁恒官方 CH341SER 驱动下载页")
        b_drv.clicked.connect(lambda: QDesktopServices.openUrl(QUrl("https://www.wch.cn/downloads/CH341SER_EXE.html")))
        dv.addWidget(b_drv)
        rl.addWidget(db)
        split.addWidget(right)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        return w

    def _build_tray(self) -> None:
        self.tray = None
        if not QSystemTrayIcon.isSystemTrayAvailable():
            return
        self.tray = QSystemTrayIcon(self)
        self.tray.setIcon(self.windowIcon())
        self.tray.setToolTip(WINDOW_TITLE)
        menu = QMenu()
        a_show = QAction("显示主界面", self)
        a_show.triggered.connect(self._restore_from_tray)
        a_sync = QAction("立即同步", self)
        a_sync.triggered.connect(self._manual_sync)
        a_quit = QAction("退出软件", self)
        a_quit.triggered.connect(self._quit_for_real)
        menu.addAction(a_show)
        menu.addAction(a_sync)
        menu.addSeparator()
        menu.addAction(a_quit)
        self.tray.setContextMenu(menu)
        self.tray.activated.connect(self._on_tray_activated)
        self.tray.show()

    # ------------------------------------------------------------------ helpers
    def _on_tray_activated(self, reason) -> None:
        if reason in (QSystemTrayIcon.ActivationReason.DoubleClick, QSystemTrayIcon.ActivationReason.Trigger):
            self._restore_from_tray()

    def _restore_from_tray(self) -> None:
        self.showNormal()
        self.raise_()
        self.activateWindow()

    def closeEvent(self, event: QCloseEvent) -> None:
        if not self._force_quit and self.store.settings.get("minimize_to_tray", True) and self.tray is not None:
            event.ignore()
            self.hide()
            self.tray.showMessage(APP_NAME, "已最小化到系统托盘。右键托盘图标可彻底退出。", QSystemTrayIcon.MessageIcon.Information, 2500)
            return
        self._cleanup_on_exit()
        event.accept()

    def _quit_for_real(self) -> None:
        self._force_quit = True
        self.close()

    def _cleanup_on_exit(self) -> None:
        try:
            self.player.stop()
        except Exception:
            pass
        if self.worker_thread.isRunning():
            # Disconnect client in worker via blocking queued job? Simpler: close serial handle safely then stop thread.
            try:
                self.worker.close_client()
            except Exception:
                pass
            self.worker_thread.quit()
            self.worker_thread.wait(2000)

    def _submit(self, job_id: str, fn, handler=None, allow_cancel: bool = False) -> bool:
        if self._busy:
            self.statusBar().showMessage(f"正在执行“{self._active_job}”，请稍候再操作…", 3000)
            return False
        self._busy = True
        self._active_job = job_id
        if handler:
            self._job_handlers[job_id] = handler
        self._cancel_event.clear()
        if allow_cancel:
            self.progress.setValue(0)
            self.progress.setVisible(True)
            self.btn_cancel.setVisible(True)
        self.worker.runRequested.emit(job_id, fn)
        return True

    def _on_job_started(self, job_id: str) -> None:
        self.statusBar().showMessage(f"正在执行：{job_id}…")

    def _on_progress(self, done: int, total: int, msg: str) -> None:
        if total > 0:
            self.progress.setValue(min(100, int(done * 100 / total)))
        self.progress.setVisible(True)
        self.statusBar().showMessage(msg)

    def _cancel_current(self) -> None:
        self._cancel_event.set()
        self.statusBar().showMessage("正在取消，请等待当前分片传输结束…")

    def _on_job_done(self, job_id: str, result, err: str) -> None:
        self._busy = False
        self._active_job = ""
        self.progress.setVisible(False)
        self.btn_cancel.setVisible(False)
        handler = self._job_handlers.pop(job_id, None)

        if err:
            if err.startswith("用户取消"):
                self.statusBar().showMessage(err, 5000)
            else:
                self.statusBar().showMessage(f"操作失败：{err}", 8000)
                if job_id not in ("status_poll", "auto_sync"):
                    QMessageBox.warning(self, APP_NAME, f"操作未完成：\n\n{err}")
            if not self.connected and job_id in ("connect",):
                self._set_conn_ui(False, "")
            return

        self.statusBar().showMessage("操作完成", 4000)
        if handler:
            try:
                handler(result)
            except Exception as e:
                QMessageBox.warning(self, APP_NAME, f"结果处理异常：{e}")

    def _on_conn_changed(self, ok: bool, label: str) -> None:
        self.connected = ok
        self.conn_label = label
        self._set_conn_ui(ok, label)
        if not ok:
            self.last_status = None
            self.lbl_status_line.setText("设备状态：未连接。可先用“演示模拟器”体验全部功能。")
        else:
            self._poll_status(force=True)

    def _set_conn_ui(self, ok: bool, label: str) -> None:
        if ok:
            self.lbl_conn_dot.setText(f"● 已连接：{label}")
            self.lbl_conn_dot.setStyleSheet("color:#2E8B57; font-weight:bold;")
            self.btn_connect.setText("断开连接")
            self.btn_mock.setEnabled(False)
        else:
            self.lbl_conn_dot.setText("● 未连接")
            self.lbl_conn_dot.setStyleSheet("color:#8A837A; font-weight:bold;")
            self.btn_connect.setText("连接设备")
            self.btn_mock.setEnabled(True)

    def _reload_ports(self) -> None:
        prev = self.cb_ports.currentData()
        self.cb_ports.clear()
        ports = list_serial_ports()
        for p in ports:
            tag = " [CH340]" if p["is_ch340"] else ""
            self.cb_ports.addItem(f"{p['port']} — {p['description']}{tag}", p["port"])
        # Choose preferred: saved last_port > previous > first CH340
        want = self.store.settings.get("last_port") or prev
        chosen = -1
        if want:
            for i in range(self.cb_ports.count()):
                if self.cb_ports.itemData(i) == want:
                    chosen = i
                    break
        if chosen < 0 and ports:
            chosen = 0
        if chosen >= 0:
            self.cb_ports.setCurrentIndex(chosen)
        if not ports:
            self.cb_ports.addItem("未发现串口（请插底座 USB 或装 CH340 驱动）", "")

    # ------------------------------------------------------------------ connection & status
    def _toggle_connect(self) -> None:
        if self.connected:
            self._submit("disconnect", lambda w: w.do_disconnect(), lambda _r: None)
            return
        port = self.cb_ports.currentData()
        if not port:
            QMessageBox.information(self, APP_NAME, "未找到可用串口。请先安装 CH340 驱动并用 Type-C 线连接底座，或点击“演示模拟器”。")
            return
        self.store.settings["last_port"] = port
        self.store.save_settings()
        self._submit("connect", lambda w, p=port: w.do_connect(p), self._after_connect)

    def _connect_mock(self) -> None:
        if self.connected:
            QMessageBox.information(self, APP_NAME, "请先断开当前连接再开启演示模拟器。")
            return
        self._submit("connect", lambda w: w.do_connect_mock(), self._after_connect)

    def _after_connect(self, res: dict) -> None:
        self.last_status = res.get("status")
        self._update_status_widgets(self.last_status)
        self.statusBar().showMessage(f"已连接 {res.get('version')}", 5000)

    def _poll_status(self, force: bool = False) -> None:
        if not self.connected or self._busy:
            return
        def handler(st):
            self.last_status = st
            self._update_status_widgets(st)
        self._submit("status_poll", lambda w: w.require_client().get_status(), handler)

    def _update_status_widgets(self, st) -> None:
        if st is None:
            return
        self.lbl_status_line.setText("设备状态：" + st.summary_text().replace("\n", "　|　"))
        pomo_names = ["空闲", "倒计时中", "已暂停", "时间到！"]
        self.lbl_pomo_state.setText(
            f"设备番茄钟：{pomo_names[st.pomo_state] if 0 <= st.pomo_state < 4 else st.pomo_state} · "
            f"剩余 {st.pomo_rem_sec // 60:02d}:{st.pomo_rem_sec % 60:02d} · 设定 {st.pomo_min_set} 分钟"
        )
        self.store.settings["cached_battery_pct"] = round(st.battery_percent, 1)
        self.store.save_settings()

    # ------------------------------------------------------------------ weather & sync
    def _save_quick_opts(self, *_args) -> None:
        s = self.store.settings
        s["auto_sync"] = self.chk_auto_sync.isChecked()
        s["sync_interval_min"] = int(self.sp_sync_min.value())
        s["auto_push_todos"] = self.chk_auto_push.isChecked()
        s["minimize_to_tray"] = self.chk_tray.isChecked()
        self.store.save_settings()
        if hasattr(self, "sync_timer"):
            self.sync_timer.setInterval(s["sync_interval_min"] * 60 * 1000)

    def _read_weather_cfg_from_widgets(self) -> dict:
        return {
            "provider": self.cb_provider.currentData(),
            "key": self.ed_qkey.text().strip(),
            "host": self.ed_qhost.text().strip() or "https://devapi.qweather.com",
            "city": self.ed_city.text().strip(),
            "loc_id": self.ed_loc_id.text().strip(),
        }

    def _weather_job(self, cfg: dict) -> WeatherInfo:
        return self.weather_client.fetch(cfg["provider"], cfg["city"], cfg["key"], cfg["host"], cfg["loc_id"])

    def _fetch_weather_only(self) -> None:
        self._save_all_settings(silent=True)
        cfg = self._read_weather_cfg_from_widgets()

        def done(res):
            w = res["weather"]
            self._cache_weather(w)
            self.rebuild_preview(use_cached_pages=False)
            QMessageBox.information(self, APP_NAME, f"天气获取成功：{w.city} · {w.text} {w.temp_c}°C\n来源：{w.source}")

        self._submit("fetch_weather", lambda _w, c=cfg: {"weather": self._weather_job(c)}, done)

    def _test_weather_settings(self) -> None:
        self._save_all_settings(silent=True)
        cfg = self._read_weather_cfg_from_widgets()

        def done(res):
            w = res["weather"]
            self._cache_weather(w)
            self.rebuild_preview(use_cached_pages=False)
            QMessageBox.information(self, APP_NAME, f"接口测试成功！\n{w.city}：{w.text}，当前 {w.temp_c}°C（最低/最高 {w.temp_range_str()}），湿度 {w.humidity}%")

        self._submit("test_weather", lambda _w, c=cfg: {"weather": self._weather_job(c)}, done)

    def _cache_weather(self, w: WeatherInfo) -> None:
        self.current_weather = w
        self.store.settings["cached_weather"] = w.to_dict()
        self.store.save_settings()
        self.lbl_weather_big.setText(f"{w.city} · {w.text} {w.temp_c}°C")
        self.lbl_weather_sub.setText(
            f"今日区间 {w.temp_range_str()} · 体感 {w.feels_like_c}°C · 湿度 {w.humidity}% · {w.wind}\n"
            f"来源：{w.source} · 更新于 {w.updated_at}（缓存离线时展示上次数据）"
        )

    def _manual_sync(self) -> None:
        self._do_sync(fetch_weather=True, push=True)

    def _auto_sync_tick(self) -> None:
        if not self.store.settings.get("auto_sync", True):
            return
        if not self.connected or self._busy:
            return
        self._do_sync(fetch_weather=True, push=True, silent=True)

    def _auto_push_todos_now(self) -> None:
        if not self.store.settings.get("auto_push_todos", True) or not self.connected or self._busy:
            return
        self._do_sync(fetch_weather=False, push=True, silent=True)

    def _do_sync(self, fetch_weather: bool, push: bool, silent: bool = False) -> None:
        if not self.connected:
            if not silent:
                QMessageBox.information(self, APP_NAME, "设备未连接，无法推送到墨水屏。\n您可以先点击右上角“连接设备”，或点“演示模拟器”预览流程。")
            return
        self._save_all_settings(silent=True)
        cfg = self._read_weather_cfg_from_widgets()
        cached_w = self.current_weather
        battery_pct = self.store.settings.get("cached_battery_pct", 85)
        if self.last_status is not None:
            battery_pct = self.last_status.battery_percent
        todos_snapshot = [dict(t) for t in self.store.todos]
        show_slot = 0

        def job(w):
            c = w.require_client()
            if fetch_weather or cached_w is None:
                weather = self._weather_job(cfg)
            else:
                weather = cached_w
            return w.do_sync_pages(weather, todos_snapshot, battery_pct, show_slot, push=push)

        def done(res):
            self._cache_weather(res["weather"])
            self.preview_pages = res["pages"]
            self.last_status = res["status"]
            self._update_status_widgets(res["status"])
            self._update_preview_label()
            self.statusBar().showMessage(f"已同步 {len(res['pages'])} 页到墨水屏并切换显示", 6000)

        self._submit("sync_pages", job, done, allow_cancel=push)

    def rebuild_preview(self, use_cached_pages: bool = False) -> None:
        battery_pct = self.store.settings.get("cached_battery_pct", 85)
        if self.last_status is not None:
            battery_pct = self.last_status.battery_percent
        self.preview_pages = render_pages(self.current_weather, self.store.todos, battery_pct)
        self._update_preview_label()

    def _update_preview_label(self) -> None:
        n = max(1, len(self.preview_pages))
        self.sp_preview_page.blockSignals(True)
        self.sp_preview_page.setMaximum(n)
        if self.sp_preview_page.value() > n:
            self.sp_preview_page.setValue(1)
        cur = self.sp_preview_page.value()
        self.sp_preview_page.blockSignals(False)
        if self.preview_pages:
            idx = min(cur - 1, len(self.preview_pages) - 1)
            pm = bitmap_to_preview_image(self.preview_pages[idx], 2)
            qimg = QImage(pm.tobytes("raw", "RGB"), pm.width, pm.height, pm.width * 3, QImage.Format.Format_RGB888).copy()
            self.lbl_preview.setPixmap(QPixmap.fromImage(qimg))

    def _show_preview_page_on_device(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        slot = self.sp_preview_page.value() - 1
        max_cached = self.last_status.page_count if self.last_status else len(self.preview_pages)
        if slot >= max_cached:
            QMessageBox.information(self, APP_NAME, "该页尚未推送到设备缓存，请先点“立即同步到墨水屏”。")
            return
        self._submit("show_page", lambda w, s=slot: w.require_client().show_page(s) or f"已切换设备显示第 {slot+1} 页", lambda r: self.statusBar().showMessage(r, 4000))

    def _full_refresh_screen(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        self._submit("full_refresh", lambda w: w.require_client().full_refresh() or "已下发屏幕全刷指令（约 2~4 秒闪屏去残影）", lambda r: self.statusBar().showMessage(r, 5000))

    def _clear_pages(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        if QMessageBox.question(self, APP_NAME, "确定清空设备 Flash 内缓存的天气/待办页面吗？") != QMessageBox.StandardButton.Yes:
            return
        self._submit("clear_pages", lambda w: w.require_client().clear_pages() or "已清空设备缓存页", lambda r: (self._poll_status(True), self.statusBar().showMessage(r, 4000)))

    def _pomo_cmd(self, act: int) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        dm = int(self.sp_pomo_min.value())
        self._submit(
            f"pomo_{act}",
            lambda w, a=act, m=dm: w.require_client().pomodoro(a, m) or "ok",
            lambda _r: self._poll_status(True),
        )

    # ------------------------------------------------------------------ todos
    def _load_settings_to_widgets(self) -> None:
        s = self.store.settings
        for wgt in (self.chk_auto_sync, self.sp_sync_min, self.chk_auto_push, self.chk_tray):
            wgt.blockSignals(True)
        self.chk_auto_sync.setChecked(bool(s["auto_sync"]))
        self.sp_sync_min.setValue(int(s["sync_interval_min"]))
        self.chk_auto_push.setChecked(bool(s["auto_push_todos"]))
        self.chk_tray.setChecked(bool(s["minimize_to_tray"]))
        for wgt in (self.chk_auto_sync, self.sp_sync_min, self.chk_auto_push, self.chk_tray):
            wgt.blockSignals(False)
        self.chk_autostart.blockSignals(True)
        self.chk_autostart.setChecked(get_autostart_enabled())
        self.chk_autostart.blockSignals(False)

        self.cb_provider.setCurrentIndex(1 if s["provider"] == "openmeteo" else 0)
        self.ed_qkey.setText(s["qweather_key"])
        self.ed_qhost.setText(s["qweather_host"])
        self.ed_city.setText(s["city"])
        self.ed_loc_id.setText(s["location_id"])
        if self.current_weather is not None:
            self._cache_weather(self.current_weather)

    def _save_all_settings(self, silent: bool = False) -> None:
        s = self.store.settings
        s["provider"] = self.cb_provider.currentData()
        s["qweather_key"] = self.ed_qkey.text().strip()
        s["qweather_host"] = self.ed_qhost.text().strip() or "https://devapi.qweather.com"
        s["city"] = self.ed_city.text().strip()
        s["location_id"] = self.ed_loc_id.text().strip()
        s["auto_sync"] = self.chk_auto_sync.isChecked()
        s["sync_interval_min"] = int(self.sp_sync_min.value())
        s["auto_push_todos"] = self.chk_auto_push.isChecked()
        s["minimize_to_tray"] = self.chk_tray.isChecked()
        s["export_dir"] = self.ed_export_dir.text().strip() or s["export_dir"]
        self.store.save_settings()
        self.sync_timer.setInterval(s["sync_interval_min"] * 60 * 1000)
        if not silent:
            self.statusBar().showMessage("设置已保存到本机配置文件", 4000)

    def _on_autostart_toggled(self, checked: bool) -> None:
        try:
            set_autostart_enabled(bool(checked))
            self.store.settings["autostart"] = bool(checked)
            self.store.save_settings()
        except Exception as e:
            QMessageBox.warning(self, APP_NAME, f"写入开机启动项失败：{e}")
            self.chk_autostart.blockSignals(True)
            self.chk_autostart.setChecked(get_autostart_enabled())
            self.chk_autostart.blockSignals(False)

    def _show_qweather_help(self) -> None:
        QMessageBox.information(
            self,
            "和风天气免费 Key 获取步骤",
            "1. 打开 https://console.qweather.com/ 注册并登录（个人开发者免费）。\n"
            "2. 在“项目管理”新建项目，添加凭据类型选“Web API”（API KEY）。\n"
            "3. 把生成的 Key 粘贴到本软件“API Key”。\n"
            "4. 若项目详情里显示了专属“API Host”（如 https://abc123.re.qweatherapi.com），请把它完整复制到“API Host”；没有专属域名则保持默认 https://devapi.qweather.com。\n"
            "5. 填城市（如 北京、上海 或 北京/东城 或直接填 LocationID）后点“测试天气接口”。\n\n"
            "备注：和风个人免费订阅足够每天几十次同步；若暂时没有 Key，可切换 Open-Meteo 先体验。",
        )

    def refresh_todo_table(self) -> None:
        self._todo_loading = True
        self.tbl_todos.setRowCount(0)
        for i, t in enumerate(self.store.todos):
            self.tbl_todos.insertRow(i)
            it_chk = QTableWidgetItem()
            it_chk.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsUserCheckable | Qt.ItemFlag.ItemIsSelectable)
            it_chk.setCheckState(Qt.CheckState.Checked if t["done"] else Qt.CheckState.Unchecked)
            self.tbl_todos.setItem(i, 0, it_chk)

            star_cb = QCheckBox()
            star_cb.setChecked(bool(t["star"]))
            star_cb.setToolTip("点击切换星标高亮")
            star_cb.toggled.connect(lambda checked, idx=i: self._on_star_toggled(idx, checked))
            cell = QWidget()
            ch = QHBoxLayout(cell)
            ch.addWidget(star_cb)
            ch.setAlignment(Qt.AlignmentFlag.AlignCenter)
            ch.setContentsMargins(0, 0, 0, 0)
            self.tbl_todos.setCellWidget(i, 1, cell)

            it_txt = QTableWidgetItem(str(t["text"]))
            if t["done"]:
                it_txt.setForeground(QColor("#9A938A"))
            self.tbl_todos.setItem(i, 2, it_txt)
        self._todo_loading = False
        self.lbl_todo_count.setText(f"共 {len(self.store.todos)} / {MAX_TODOS} 条（约 {max(1, (len(self.store.todos)+4)//5)} 屏分页）")

    def _on_todo_item_changed(self, item: QTableWidgetItem) -> None:
        if self._todo_loading or item is None:
            return
        row = item.row()
        if not (0 <= row < len(self.store.todos)):
            return
        if item.column() == 0:
            self.store.update_todo(row, done=(item.checkState() == Qt.CheckState.Checked))
        elif item.column() == 2:
            txt = item.text().strip()
            if not txt:
                self.refresh_todo_table()
                return
            self.store.update_todo(row, text=txt)
        self.refresh_todo_table()
        self.rebuild_preview()
        self._schedule_todo_push()

    def _on_star_toggled(self, row: int, checked: bool) -> None:
        if self._todo_loading or not (0 <= row < len(self.store.todos)):
            return
        self.store.update_todo(row, star=checked)
        self.rebuild_preview()
        self._schedule_todo_push()

    def _schedule_todo_push(self) -> None:
        self.refresh_todo_table()
        if self.connected and self.store.settings.get("auto_push_todos", True):
            self.todo_push_timer.start()

    def _add_todo_from_input(self) -> None:
        txt = self.ed_new_todo.text().strip()
        if not txt:
            return
        try:
            self.store.add_todo(txt, star=self.chk_new_star.isChecked())
        except ValueError as e:
            QMessageBox.warning(self, APP_NAME, str(e))
            return
        self.ed_new_todo.clear()
        self.refresh_todo_table()
        self.rebuild_preview()
        self._schedule_todo_push()

    def _move_todo(self, delta: int) -> None:
        row = self.tbl_todos.currentRow()
        if row < 0 or not (0 <= row < len(self.store.todos)):
            return
        new_row = self.store.move_todo(row, delta)
        self.refresh_todo_table()
        self.tbl_todos.setCurrentCell(new_row, 2)
        self.rebuild_preview()
        self._schedule_todo_push()

    def _star_sort_top(self) -> None:
        self.store.todos.sort(key=lambda t: (not t["star"], t["done"]))
        self.store.save_todos()
        self.refresh_todo_table()
        self.rebuild_preview()
        self._schedule_todo_push()

    def _delete_selected_todo(self) -> None:
        row = self.tbl_todos.currentRow()
        if 0 <= row < len(self.store.todos):
            self.store.delete_todo(row)
            self.refresh_todo_table()
            self.rebuild_preview()
            self._schedule_todo_push()

    def _clear_done_todos(self) -> None:
        n = self.store.clear_done()
        self.refresh_todo_table()
        self.rebuild_preview()
        self._schedule_todo_push()
        self.statusBar().showMessage(f"已清除 {n} 条已完成待办", 3000)

    # ------------------------------------------------------------------ recordings
    def _save_export_dir(self) -> None:
        self.store.settings["export_dir"] = self.ed_export_dir.text().strip()
        self.store.save_settings()

    def _browse_export_dir(self) -> None:
        d = QFileDialog.getExistingDirectory(self, "选择录音导出目录", self.ed_export_dir.text())
        if d:
            self.ed_export_dir.setText(d)
            self._save_export_dir()

    def _open_export_folder(self) -> None:
        d = Path(self.ed_export_dir.text().strip())
        d.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(d)))

    def _refresh_rec_list(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备或开启演示模拟器。")
            return
        def done(files):
            self._populate_rec_table(files)
            self.statusBar().showMessage(f"读取到 {len(files)} 个录音文件", 5000)
        self._submit("rec_list", lambda w: w.require_client().rec_list(progress=lambda d, t, m: self.worker.progress.emit(d, t, m)), done, allow_cancel=False)

    def _populate_rec_table(self, files: list[RecFileInfo]) -> None:
        self.tbl_recs.setRowCount(0)
        for i, f in enumerate(files):
            self.tbl_recs.insertRow(i)
            it_chk = QTableWidgetItem()
            it_chk.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsUserCheckable)
            it_chk.setCheckState(Qt.CheckState.Checked)
            self.tbl_recs.setItem(i, 0, it_chk)
            self.tbl_recs.setItem(i, 1, QTableWidgetItem(f.name))
            self.tbl_recs.setItem(i, 2, QTableWidgetItem(f.duration_text))
            sz_mb = f.size / (1024 * 1024)
            sz_txt = f"{sz_mb:.2f} MB" if sz_mb >= 1 else f"{f.size // 1024} KB"
            self.tbl_recs.setItem(i, 3, QTableWidgetItem(sz_txt))

    def _checked_rec_names(self, all_rows: bool = False) -> list[str]:
        names = []
        for i in range(self.tbl_recs.rowCount()):
            chk = self.tbl_recs.item(i, 0)
            if all_rows or (chk and chk.checkState() == Qt.CheckState.Checked):
                it = self.tbl_recs.item(i, 1)
                if it:
                    names.append(it.text())
        return names

    def _export_target_dir(self) -> Path:
        root = Path(self.ed_export_dir.text().strip() or str(Path.home() / "Documents" / "InkMate录音"))
        d = root / dt.datetime.now().strftime("%Y-%m-%d")
        d.mkdir(parents=True, exist_ok=True)
        return d

    @staticmethod
    def _safe_export_copy_bytes(data_bytes: bytes, folder: Path, name: str) -> Path:
        folder.mkdir(parents=True, exist_ok=True)
        target = folder / name
        if target.exists() and target.stat().st_size == len(data_bytes):
            return target  # exact same size: treat as already exported, never overwrite
        stem, suffix = target.stem, target.suffix
        k = 1
        while target.exists():
            target = folder / f"{stem}_{k}{suffix}"
            k += 1
        target.write_bytes(data_bytes)
        return target

    def _export_selected_recs(self) -> None:
        self._export_recs(self._checked_rec_names(False))

    def _export_all_recs(self) -> None:
        self._export_recs(self._checked_rec_names(True))

    def _export_recs(self, names: list[str]) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        if not names:
            QMessageBox.information(self, APP_NAME, "没有选中的录音。请先点“刷新列表”并勾选文件。")
            return
        folder = self._export_target_dir()
        self._save_export_dir()

        def job(w):
            c = w.require_client()
            saved = []
            tmp_root = folder / ".part_tmp"
            tmp_root.mkdir(exist_ok=True)
            for idx, name in enumerate(names):
                if self._cancel_event.is_set():
                    raise RuntimeError(f"用户取消了批量导出（已完成 {len(saved)}/{len(names)} 个，已导出的文件保留在 {folder}）")
                tmp_file = tmp_root / f"{uuid.uuid4().hex}.wav"
                c.rec_read(
                    name,
                    str(tmp_file),
                    progress=lambda d, t, m, i=idx, nm=name: self.worker.progress.emit(i * 10000 + int(d * 10000 / max(1, t)), len(names) * 10000, f"[{i+1}/{len(names)}] {nm}：{d//1024}/{t//1024} KB"),
                    cancel_check=self._cancel_event.is_set,
                )
                final = self._safe_export_copy_bytes(tmp_file.read_bytes(), folder, name)
                try:
                    tmp_file.unlink()
                except Exception:
                    pass
                saved.append(str(final))
            try:
                tmp_root.rmdir()
            except Exception:
                pass
            return saved

        def done(saved):
            QMessageBox.information(self, APP_NAME, f"导出完成 {len(saved)} 个文件，保存在按真实日期归类的文件夹：\n{folder}")

        self._submit("export_recs", job, done, allow_cancel=True)

    def _download_and_play_selected(self) -> None:
        names = self._checked_rec_names(False)
        if not names and self.tbl_recs.currentRow() >= 0:
            it = self.tbl_recs.item(self.tbl_recs.currentRow(), 1)
            if it:
                names = [it.text()]
        if not names:
            QMessageBox.information(self, APP_NAME, "请先在列表中勾选一个录音文件。")
            return
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        name = names[0]
        cache_dir = self.store.data_dir / "play_cache"
        cache_dir.mkdir(parents=True, exist_ok=True)
        tmp = cache_dir / f"tmp_{uuid.uuid4().hex[:6]}.wav"
        final = cache_dir / name

        def job(w):
            w.require_client().rec_read(
                name, str(tmp),
                progress=lambda d, t, m: self.worker.progress.emit(d, t, f"下载 {name}：{d//1024}/{t//1024} KB"),
                cancel_check=self._cancel_event.is_set,
            )
            os.replace(tmp, final)
            return str(final)

        def done(path):
            self.play_wav_file(path)

        self._submit("dl_play", job, done, allow_cancel=True)

    def _rename_rec(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        row = self.tbl_recs.currentRow()
        if row < 0:
            QMessageBox.information(self, APP_NAME, "请先选中要重命名的文件。")
            return
        old = self.tbl_recs.item(row, 1).text()
        from PySide6.QtWidgets import QInputDialog

        new, ok = QInputDialog.getText(self, "重命名卡内录音", "新文件名（字母/数字/下划线，须以 .wav 结尾）：", text=old)
        if not ok or not new.strip() or new.strip() == old:
            return
        new = new.strip()
        self._submit("rec_rename", lambda w, o=old, n=new: w.require_client().rec_rename(o, n) or "重命名成功", lambda r: (self._refresh_rec_list(), self.statusBar().showMessage(r, 4000)))

    def _delete_rec(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        names = self._checked_rec_names(False)
        if not names and self.tbl_recs.currentRow() >= 0:
            names = [self.tbl_recs.item(self.tbl_recs.currentRow(), 1).text()]
        if not names:
            return
        if QMessageBox.question(self, APP_NAME, f"确定从 TF 卡删除以下 {len(names)} 个录音吗？此操作不可恢复：\n" + "\n".join(names[:10])) != QMessageBox.StandardButton.Yes:
            return

        def job(w):
            c = w.require_client()
            for n in names:
                c.rec_delete(n)
            return f"已删除 {len(names)} 个文件"

        self._submit("rec_delete", job, lambda r: (self._refresh_rec_list(), self.statusBar().showMessage(r, 4000)))

    def _toggle_recording(self) -> None:
        if not self.connected:
            QMessageBox.information(self, APP_NAME, "请先连接设备。")
            return
        is_rec = bool(self.last_status and self.last_status.rec_state in (1, 2))
        start = not is_rec

        def done(_r):
            self._poll_status(True)
            self._refresh_rec_list()

        self._submit("rec_ctl", lambda w, s=start: w.require_client().rec_control(s) or "ok", done)

    def _import_from_folder(self) -> None:
        d = QFileDialog.getExistingDirectory(self, "选择读卡器中的 REC 文件夹（或直接选盘符根目录）")
        if not d:
            return
        src = Path(d)
        wavs = list(src.glob("*.wav")) + list((src / "REC").glob("*.wav") if (src / "REC").is_dir() else [])
        seen = {}
        for p in wavs:
            seen[str(p.resolve())] = p
        wavs = list(seen.values())
        if not wavs:
            QMessageBox.information(self, APP_NAME, f"在 {src} 或其 REC 子目录下没有找到 .wav 文件。")
            return
        # Group by each file's last-modified real calendar date (more faithful than copy day)
        count = 0
        root = Path(self.ed_export_dir.text().strip())
        for p in wavs:
            fdate = dt.datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d")
            folder = root / fdate
            data = p.read_bytes()
            self._safe_export_copy_bytes(data, folder, p.name)
            count += 1
        QMessageBox.information(self, APP_NAME, f"已从读卡器归类复制 {count} 个录音文件到：\n{root}\n（按文件最后修改日期分文件夹）")

    # ------------------------------------------------------------------ audio playback
    def play_wav_file(self, path: str) -> None:
        self.player.stop()
        self.player.setSource(QUrl.fromLocalFile(path))
        self.lbl_now_playing.setText(f"正在播放：{Path(path).name}（{path}）")
        self.player.play()

    def _open_local_wav(self) -> None:
        p, _ = QFileDialog.getOpenFileName(self, "选择 WAV 文件", self.ed_export_dir.text(), "WAV 音频 (*.wav)")
        if p:
            self.play_wav_file(p)

    def _toggle_play(self) -> None:
        if self.player.playbackState() == QMediaPlayer.PlaybackState.PlayingState:
            self.player.pause()
        else:
            self.player.play()

    def _on_play_pos(self, pos: int) -> None:
        if not self._play_slider_drag:
            self.sld_pos.setValue(pos)
        self.lbl_play_time.setText(f"{self._fmt_ms(self.player.position())} / {self._fmt_ms(self.player.duration())}")

    def _on_play_dur(self, dur: int) -> None:
        self.sld_pos.setRange(0, max(1, dur))

    def _on_play_state(self, state) -> None:
        self.btn_play_pause.setText("暂停" if state == QMediaPlayer.PlaybackState.PlayingState else "播放 / 暂停")

    def _seek_released(self) -> None:
        self.player.setPosition(self.sld_pos.value())
        self._play_slider_drag = False

    @staticmethod
    def _fmt_ms(ms: int) -> str:
        s = max(0, int(ms // 1000))
        return f"{s // 60:02d}:{s % 60:02d}"

    # ------------------------------------------------------------------ flash & help
    def _choose_fw_file(self) -> None:
        p, _ = QFileDialog.getOpenFileName(self, "选择固件 .bin", str(default_firmware_file().parent), "固件文件 (*.bin)")
        if p:
            self.custom_fw_path = p
            self.lbl_fw_file.setText(f"自定义固件：{p}")
            self.btn_flash.setText("烧录所选自定义固件")

    def _start_flash(self) -> None:
        port = self.cb_ports.currentData()
        if not port and self.connected and not self.worker.is_mock:
            port = self.worker.port
        if not port:
            QMessageBox.warning(self, APP_NAME, "请先选择真实 CH340 串口（演示模拟器不能烧录固件）。")
            return
        if self.worker.is_mock:
            QMessageBox.information(self, APP_NAME, "当前处于演示模拟器模式，不能烧录。请先断开模拟器并连接真实串口。")
            return
        if QMessageBox.question(
            self,
            "确认烧录固件",
            f"即将通过串口 {port} 烧录固件到 ESP32-S3：\n{self.custom_fw_path or default_firmware_file()}\n\n烧录期间设备会重启进入下载模式，请保持 USB 连接。是否继续？",
        ) != QMessageBox.StandardButton.Yes:
            return
        bin_path = self.custom_fw_path or None
        self.flash_log.clear()
        self.tabs.setCurrentIndex(3)
        self._submit("flash", lambda w, p=port, bp=bin_path: w.do_flash(p, bp, 460800), self._after_flash, allow_cancel=False)

    def _after_flash(self, _res) -> None:
        self._append_flash_log("烧录结束，尝试自动重新连接设备…")
        port = self.cb_ports.currentData()
        if port:
            QTimer.singleShot(1500, lambda: self._submit("connect", lambda w, p=port: w.do_connect(p), self._after_connect))

    def _append_flash_log(self, line: str) -> None:
        self.flash_log.appendPlainText(line)
        sb = self.flash_log.verticalScrollBar()
        sb.setValue(sb.maximum())
