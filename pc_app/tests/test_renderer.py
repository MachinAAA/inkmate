import datetime

from PIL import Image

from pc_app.protocol import MAX_CACHE_PAGES, PAGE_BYTES, PAGE_H, PAGE_W
from pc_app.renderer import bitmap_to_preview_image, chunk_todos, render_pages
from pc_app.weather import WeatherInfo, qweather_icon_to_kind


def test_qweather_icon_mapping():
    assert qweather_icon_to_kind("100") == "sunny"
    assert qweather_icon_to_kind("104") == "cloudy"
    assert qweather_icon_to_kind("305") == "rain"
    assert qweather_icon_to_kind("303") == "thunder"
    assert qweather_icon_to_kind("401") == "snow"
    assert qweather_icon_to_kind("501") == "fog"


def test_render_pages_format_and_capacity():
    w = WeatherInfo(city="测试城", text="晴", icon_kind="sunny", temp_c=23, temp_min_c=15, temp_max_c=26)
    todos = [{"text": f"第 {i+1} 条待办事项测试文字", "done": i % 4 == 0, "star": i % 3 == 0} for i in range(50)]
    pages = render_pages(w, todos, 66, datetime.datetime(2026, 12, 31, 9, 5))
    # 50 items / 5 per page = 10 pages, <= hardware MAX_CACHE_PAGES=12
    assert len(pages) == 10 <= MAX_CACHE_PAGES
    for p in pages:
        assert len(p) == PAGE_BYTES == 4736
    # Check pixel convention: mode '1' MSB-first, 1=white
    blank = Image.new("1", (PAGE_W, PAGE_H), 1).tobytes()
    assert blank[0] == 0xFF
    pv = bitmap_to_preview_image(pages[0], 2)
    assert pv.size == (PAGE_W * 2, PAGE_H * 2)


def test_all_weather_icons_render():
    for kind in ("sunny", "partly", "cloudy", "rain", "snow", "thunder", "fog"):
        w = WeatherInfo(city="上海", text="测试", icon_kind=kind, temp_c=-3)
        pages = render_pages(w, [], 100, datetime.datetime(2026, 1, 1))
        assert len(pages) == 1 and len(pages[0]) == PAGE_BYTES
