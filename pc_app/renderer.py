"""Render weather + Chinese todos into 296x128 1-bit e-paper bitmap pages.

Output bytes match firmware `Canvas` and SSD1680 RAM layout:
  296*128/8 = 4736 bytes, MSB first, 1 = white, 0 = black.
"""
from __future__ import annotations

import datetime as dt
import math
import os
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont

from .protocol import PAGE_BYTES, PAGE_H, PAGE_W

WEEK_CN = ["周一", "周二", "周三", "周四", "周五", "周六", "周日"]
ITEMS_PER_PAGE = 5

_FONT_CACHE: dict[tuple[int, bool], ImageFont.FreeTypeFont] = {}


def _font_path(bold: bool = False) -> str | None:
    win = os.environ.get("WINDIR", r"C:\Windows")
    candidates = (
        [Path(win) / "Fonts" / "msyhbd.ttc", Path(win) / "Fonts" / "simhei.ttf", Path(win) / "Fonts" / "msyh.ttc"]
        if bold
        else [Path(win) / "Fonts" / "msyh.ttc", Path(win) / "Fonts" / "simhei.ttf", Path(win) / "Fonts" / "simsun.ttc"]
    )
    for p in candidates:
        if p.exists():
            return str(p)
    return None


def get_font(size: int, bold: bool = False):
    key = (size, bold)
    if key not in _FONT_CACHE:
        fp = _font_path(bold)
        if fp:
            _FONT_CACHE[key] = ImageFont.truetype(fp, size=size)
        else:
            _FONT_CACHE[key] = ImageFont.load_default()
    return _FONT_CACHE[key]


def draw_weather_icon(draw: ImageDraw.ImageDraw, x: int, y: int, size: int, kind: str) -> None:
    """Draw a crisp monochrome weather icon inside (x, y, size, size)."""
    s = size / 40.0  # scale relative to 40x40 design grid

    def P(vx: float, vy: float) -> tuple[float, float]:
        return (x + vx * s, y + vy * s)

    lw = max(2, int(round(2.2 * s)))

    def sun(cx: float, cy: float, r: float) -> None:
        cxp, cyp = P(cx, cy)
        rp = r * s
        draw.ellipse([cxp - rp, cyp - rp, cxp + rp, cyp + rp], outline=0, width=lw)
        for a in range(0, 360, 45):
            rad = math.radians(a)
            r1, r2 = r + 4, r + 8
            x1, y1 = P(cx + r1 * math.cos(rad), cy + r1 * math.sin(rad))
            x2, y2 = P(cx + r2 * math.cos(rad), cy + r2 * math.sin(rad))
            draw.line([x1, y1, x2, y2], fill=0, width=lw)

    def cloud(ox: float = 0, oy: float = 0) -> None:
        # Cloud outline made of overlapping circles + bottom bar, interior filled white first
        pts = [P(10 + ox, 26 + oy), P(30 + ox, 26 + oy)]
        x1, y1 = P(7 + ox, 16 + oy)
        x2, y2 = P(20 + ox, 26 + oy)
        x3, y3 = P(16 + ox, 13 + oy)
        x4, y4 = P(29 + ox, 24 + oy)
        x5, y5 = P(22 + ox, 15 + oy)
        x6, y6 = P(34 + ox, 27 + oy)
        draw.polygon([P(9 + ox, 26 + oy), P(32 + ox, 26 + oy), P(30 + ox, 19 + oy), P(13 + ox, 19 + oy)], fill=255)
        draw.ellipse([P(8 + ox, 17 + oy), P(20 + ox, 27 + oy)], fill=255, outline=0, width=lw)
        draw.ellipse([P(15 + ox, 11 + oy), P(29 + ox, 26 + oy)], fill=255, outline=0, width=lw)
        draw.ellipse([P(23 + ox, 16 + oy), P(34 + ox, 27 + oy)], fill=255, outline=0, width=lw)
        draw.rectangle([P(9 + ox, 21 + oy), P(32 + ox, 26 + oy)], fill=255)
        draw.line([*P(10 + ox, 26 + oy), *P(31 + ox, 26 + oy)], fill=0, width=lw)

    k = kind or "partly"
    if k == "sunny":
        sun(20, 20, 9)
    elif k == "partly":
        sun(14, 13, 6.5)
        cloud(2, 5)
    elif k == "cloudy":
        cloud(0, 2)
    elif k in ("rain", "thunder"):
        cloud(0, -3)
        if k == "thunder":
            draw.polygon([P(20, 23), P(14, 32), P(19, 32), P(16, 38), P(26, 28), P(21, 28), P(25, 23)], fill=0)
        else:
            for rx in (12, 20, 28):
                draw.line([*P(rx, 27), *P(rx - 2, 33)], fill=0, width=lw)
    elif k == "snow":
        cloud(0, -3)
        for sx, sy in ((12, 30), (20, 32), (28, 30)):
            draw.line([*P(sx - 2, sy), *P(sx + 2, sy)], fill=0, width=max(1, lw - 1))
            draw.line([*P(sx, sy - 2), *P(sx, sy + 2)], fill=0, width=max(1, lw - 1))
    else:  # fog
        draw.ellipse([P(12, 7), P(28, 19)], outline=0, width=lw)
        for yy, x0, x1 in ((21, 5, 35), (27, 9, 37), (33, 4, 30)):
            draw.line([*P(x0, yy), *P(x1, yy)], fill=0, width=lw)


def draw_battery_icon(draw: ImageDraw.ImageDraw, x: int, y: int, pct: float) -> None:
    w, h = 22, 11
    draw.rectangle([x, y, x + w - 1, y + h - 1], outline=0, width=1)
    draw.rectangle([x + w, y + 3, x + w + 1, y + h - 4], fill=0)
    inner = max(0, min(w - 4, int(round((w - 4) * pct / 100.0))))
    if inner > 0:
        draw.rectangle([x + 2, y + 2, x + 2 + inner - 1, y + h - 3], fill=0)


def _fit_text(draw: ImageDraw.ImageDraw, text: str, font, max_w: int) -> str:
    if draw.textlength(text, font=font) <= max_w:
        return text
    ell = "…"
    cur = text
    while cur and draw.textlength(cur + ell, font=font) > max_w:
        cur = cur[:-1]
    return cur + ell


def chunk_todos(todos: list[dict[str, Any]]) -> list[list[dict[str, Any]]]:
    active = list(todos[:50])
    return [active[i : i + ITEMS_PER_PAGE] for i in range(0, len(active), ITEMS_PER_PAGE)] or [[]]


def render_pages(
    weather: Any,
    todos: list[dict[str, Any]],
    battery_pct: float = 85,
    now: dt.datetime | None = None,
) -> list[bytes]:
    """Render 1..10 pages (<= MAX_CACHE_PAGES=12), each exactly 4736 bytes."""
    now = now or dt.datetime.now()
    groups = chunk_todos(todos)
    total = len(groups)
    pages: list[bytes] = []

    for pidx, group in enumerate(groups):
        img = Image.new("L", (PAGE_W, PAGE_H), 255)
        d = ImageDraw.Draw(img)

        if pidx == 0:
            # Compact 32px weather header
            kind = getattr(weather, "icon_kind", "partly") if weather is not None else "partly"
            draw_weather_icon(d, 3, 2, 28, kind)
            f_temp = get_font(22, True)
            f_norm = get_font(13, False)
            f_bold = get_font(13, True)
            f_small = get_font(11, False)
            temp_str = f"{getattr(weather, 'temp_c', '--')}°C" if weather is not None else "--°C"
            d.text((36, -1), temp_str, fill=0, font=f_temp)
            tw = d.textlength(temp_str, font=f_temp)
            city = getattr(weather, "city", "") if weather is not None else ""
            wtext = getattr(weather, "text", "") if weather is not None else "未同步天气"
            info_txt = _fit_text(d, f"{wtext} {city}".strip(), f_small, max(30, int(198 - (40 + tw))))
            d.text((40 + tw, 3), info_txt, fill=0, font=f_small)
            if weather is not None and (getattr(weather, "temp_min_c", None) is not None):
                d.text((40 + tw, 17), weather.temp_range_str(), fill=0, font=f_small)

            # Date right-aligned at x<=291 on line 1
            date_s = f"{now.month}月{now.day}日 {WEEK_CN[now.weekday()]}"
            dw = d.textlength(date_s, font=f_small)
            d.text((290 - dw, 3), date_s, fill=0, font=f_small)
            # Battery icon + percentage on line 2 (right-aligned, icon left of text)
            btxt = f"{int(round(battery_pct))}%"
            btw = d.textlength(btxt, font=f_small)
            btx = 290 - btw
            d.text((btx, 18), btxt, fill=0, font=f_small)
            draw_battery_icon(d, int(btx - 27), 18, battery_pct)
            d.line([(0, 31), (PAGE_W - 1, 31)], fill=0, width=1)
            start_y, pitch = 34, 16
        else:
            f_bold = get_font(13, True)
            f_small = get_font(11, False)
            d.text((4, 4), f"待办事项 {pidx + 1}/{total}", fill=0, font=f_bold)
            mini = f"{getattr(weather, 'temp_c', '--')}° {getattr(weather, 'text', '')}" if weather is not None else ""
            if mini.strip():
                mw = d.textlength(mini, font=f_small)
                d.text((290 - mw, 6), mini, fill=0, font=f_small)
            d.line([(0, 23), (PAGE_W - 1, 23)], fill=0, width=1)
            start_y, pitch = 27, 17

        if not todos:
            f_empty = get_font(13, False)
            msg = "暂无待办事项 · 可在电脑端添加并同步"
            mw = d.textlength(msg, font=f_empty)
            d.text(((PAGE_W - mw) / 2, 62), msg, fill=0, font=f_empty)
        else:
            idx_base = pidx * ITEMS_PER_PAGE
            for i, t in enumerate(group):
                y = start_y + i * pitch
                # Checkbox
                d.rectangle([4, y + 2, 13, y + 11], outline=0, width=1)
                done = bool(t.get("done"))
                star = bool(t.get("star"))
                if done:
                    d.line([6, y + 7, 8, y + 9, 11, y + 4], fill=0, width=2)
                tx = 18
                if star:
                    d.text((tx, y), "★", fill=0, font=get_font(12, True))
                    tx += 15
                txt = _fit_text(d, str(t.get("text", "")), f_bold if star and not done else f_norm, 286 - tx)
                d.text((tx, y - 1), txt, fill=0, font=f_bold if star and not done else f_norm)
                if done:
                    tw = d.textlength(txt, font=f_norm)
                    d.line([tx, y + 7, tx + tw, y + 7], fill=0, width=1)

        # Bottom strip y=115..127: left x0..84 reserved for firmware REC badge.
        f_foot = get_font(11, False)
        pg_txt = f"{pidx + 1}/{total}"
        d.text((291 - d.textlength(pg_txt, font=f_foot), 116), pg_txt, fill=0, font=f_foot)
        mid_txt = f"同步 {now.strftime('%H:%M')}"
        d.text((120, 116), mid_txt, fill=0, font=f_foot)

        bw = img.point(lambda v: 255 if v >= 150 else 0).convert("1", dither=Image.Dither.NONE)
        raw = bw.tobytes()
        assert len(raw) == PAGE_BYTES
        pages.append(raw)
    return pages


def bitmap_to_preview_image(raw: bytes, scale: int = 3) -> Image.Image:
    """Convert 4736-byte MSB-first 1=white frame into a scaled Pillow RGB image for GUI preview."""
    img = Image.frombytes("1", (PAGE_W, PAGE_H), raw)
    out = img.convert("RGB")
    if scale != 1:
        out = out.resize((PAGE_W * scale, PAGE_H * scale), Image.Resampling.NEAREST)
    return out
