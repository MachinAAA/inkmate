"""Persistent settings, todo list, and Windows startup entry (HKCU Run, default OFF)."""
from __future__ import annotations

import copy
import json
import os
import sys
import uuid
import winreg
from pathlib import Path
from typing import Any

DEFAULT_SETTINGS: dict[str, Any] = {
    "provider": "qweather",  # "qweather" or "openmeteo"
    "qweather_key": "",
    "qweather_host": "https://devapi.qweather.com",
    "city": "北京",
    "location_id": "",  # optional explicit QWeather LocationID to skip city lookup
    "auto_sync": True,  # confirmed by user (Q9): auto sync while on dock & app running
    "sync_interval_min": 30,
    "auto_push_todos": True,
    "show_slot_after_sync": 0,
    "minimize_to_tray": True,
    "autostart": False,  # default OFF per confirmed spec
    "export_dir": "",
    "last_port": "",
    "cached_weather": {},
    "cached_battery_pct": 85,
}

RUN_KEY_PATH = r"Software\Microsoft\Windows\CurrentVersion\Run"
RUN_VALUE_NAME = "InkMate"


def app_data_dir() -> Path:
    base = os.environ.get("APPDATA")
    if base:
        p = Path(base) / "InkMate"
    else:
        p = Path.home() / ".inkmate"
    p.mkdir(parents=True, exist_ok=True)
    return p


def _atomic_write_json(path: Path, data: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def get_autostart_enabled() -> bool:
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY_PATH, 0, winreg.KEY_READ) as k:
            val, _ = winreg.QueryValueEx(k, RUN_VALUE_NAME)
            return bool(val)
    except FileNotFoundError:
        return False
    except OSError:
        return False


def set_autostart_enabled(enable: bool) -> None:
    if enable:
        if getattr(sys, "frozen", False):
            cmd = f'"{sys.executable}"'
        else:
            script = Path(__file__).resolve().parent.parent / "run_app.py"
            cmd = f'"{sys.executable}" "{script}"'
        with winreg.CreateKeyEx(winreg.HKEY_CURRENT_USER, RUN_KEY_PATH, 0, winreg.KEY_SET_VALUE) as k:
            winreg.SetValueEx(k, RUN_VALUE_NAME, 0, winreg.REG_SZ, cmd)
    else:
        try:
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY_PATH, 0, winreg.KEY_SET_VALUE) as k:
                winreg.DeleteValue(k, RUN_VALUE_NAME)
        except FileNotFoundError:
            pass


class AppStore:
    def __init__(self, data_dir: Path | None = None) -> None:
        self.data_dir = data_dir or app_data_dir()
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.settings_path = self.data_dir / "settings.json"
        self.todos_path = self.data_dir / "todos.json"
        self.settings: dict[str, Any] = copy.deepcopy(DEFAULT_SETTINGS)
        self.todos: list[dict[str, Any]] = []
        self.load()

    def load(self) -> None:
        if self.settings_path.exists():
            try:
                raw = json.loads(self.settings_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    for k, v in DEFAULT_SETTINGS.items():
                        if k in raw and isinstance(raw[k], type(v)):
                            self.settings[k] = raw[k]
            except Exception:
                pass
        if self.todos_path.exists():
            try:
                raw = json.loads(self.todos_path.read_text(encoding="utf-8"))
                if isinstance(raw, list):
                    for item in raw:
                        if isinstance(item, dict) and isinstance(item.get("text"), str):
                            self.todos.append({
                                "id": str(item.get("id") or uuid.uuid4().hex[:8]),
                                "text": item["text"][:120],
                                "done": bool(item.get("done", False)),
                                "star": bool(item.get("star", False)),
                            })
            except Exception:
                pass
        # Sync autostart setting from actual registry state (read-only; never enables silently)
        self.settings["autostart"] = get_autostart_enabled()

    def save_settings(self) -> None:
        _atomic_write_json(self.settings_path, self.settings)

    def save_todos(self) -> None:
        if len(self.todos) > 50:
            raise ValueError("待办事项最多 50 条")
        _atomic_write_json(self.todos_path, self.todos)

    # --- Todo CRUD (max 50) ---
    def add_todo(self, text: str, star: bool = False) -> dict[str, Any]:
        text = text.strip()
        if not text:
            raise ValueError("待办内容不能为空")
        if len(self.todos) >= 50:
            raise ValueError("待办事项最多 50 条，请先清理已完成的条目")
        item = {"id": uuid.uuid4().hex[:8], "text": text[:120], "done": False, "star": bool(star)}
        self.todos.append(item)
        self.save_todos()
        return item

    def update_todo(self, idx: int, text: str | None = None, done: bool | None = None, star: bool | None = None) -> None:
        if not (0 <= idx < len(self.todos)):
            return
        t = self.todos[idx]
        if text is not None:
            t["text"] = text.strip()[:120] or t["text"]
        if done is not None:
            t["done"] = bool(done)
        if star is not None:
            t["star"] = bool(star)
        self.save_todos()

    def delete_todo(self, idx: int) -> None:
        if 0 <= idx < len(self.todos):
            self.todos.pop(idx)
            self.save_todos()

    def move_todo(self, idx: int, delta: int) -> int:
        new_idx = max(0, min(len(self.todos) - 1, idx + delta))
        if new_idx != idx and 0 <= idx < len(self.todos):
            self.todos.insert(new_idx, self.todos.pop(idx))
            self.save_todos()
        return new_idx

    def clear_done(self) -> int:
        before = len(self.todos)
        self.todos = [t for t in self.todos if not t["done"]]
        self.save_todos()
        return before - len(self.todos)
