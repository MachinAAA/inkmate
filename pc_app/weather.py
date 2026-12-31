"""Weather fetching: QWeather (和风天气, primary) and Open-Meteo (no-key fallback).

Uses direct connections (trust_env=False) because local system proxies on this PC
have been observed to break HTTPS handshakes.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import requests

WMO_TEXT = {
    0: ("晴", "sunny"),
    1: ("多云间晴", "partly"),
    2: ("多云", "partly"),
    3: ("阴", "cloudy"),
    45: ("雾", "fog"),
    48: ("雾凇", "fog"),
    51: ("毛毛雨", "rain"),
    53: ("毛毛雨", "rain"),
    55: ("毛毛雨", "rain"),
    61: ("小雨", "rain"),
    63: ("中雨", "rain"),
    65: ("大雨", "rain"),
    66: ("冻雨", "rain"),
    67: ("冻雨", "rain"),
    71: ("小雪", "snow"),
    73: ("中雪", "snow"),
    75: ("大雪", "snow"),
    77: ("雪粒", "snow"),
    80: ("阵雨", "rain"),
    81: ("阵雨", "rain"),
    82: ("暴雨", "rain"),
    85: ("阵雪", "snow"),
    86: ("阵雪", "snow"),
    95: ("雷雨", "thunder"),
    96: ("雷雨冰雹", "thunder"),
    99: ("雷雨冰雹", "thunder"),
}


def qweather_icon_to_kind(code: str) -> str:
    try:
        n = int(str(code)[:3])
    except Exception:
        return "partly"
    if n in (100, 150):
        return "sunny"
    if n in (101, 102, 103, 151, 152, 153):
        return "partly"
    if n in (104, 154):
        return "cloudy"
    if 300 <= n < 400:
        if n in (302, 303, 304):
            return "thunder"
        return "rain"
    if 400 <= n < 500:
        return "snow"
    if 500 <= n < 600:
        return "fog"
    return "partly"


@dataclass
class WeatherInfo:
    city: str
    text: str
    icon_kind: str = "sunny"
    temp_c: int = 20
    feels_like_c: int = 20
    temp_min_c: int | None = None
    temp_max_c: int | None = None
    humidity: str = ""
    wind: str = ""
    source: str = "和风天气"
    updated_at: str = ""
    extra: dict[str, Any] = field(default_factory=dict)

    def temp_range_str(self) -> str:
        if self.temp_min_c is not None and self.temp_max_c is not None:
            return f"{self.temp_min_c}°~{self.temp_max_c}°"
        return f"{self.temp_c}°C"

    def to_dict(self) -> dict[str, Any]:
        return {
            "city": self.city,
            "text": self.text,
            "icon_kind": self.icon_kind,
            "temp_c": self.temp_c,
            "feels_like_c": self.feels_like_c,
            "temp_min_c": self.temp_min_c,
            "temp_max_c": self.temp_max_c,
            "humidity": self.humidity,
            "wind": self.wind,
            "source": self.source,
            "updated_at": self.updated_at,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "WeatherInfo":
        return cls(
            city=str(d.get("city", "")),
            text=str(d.get("text", "—")),
            icon_kind=str(d.get("icon_kind", "partly")),
            temp_c=int(d.get("temp_c", 20)),
            feels_like_c=int(d.get("feels_like_c", d.get("temp_c", 20))),
            temp_min_c=d.get("temp_min_c"),
            temp_max_c=d.get("temp_max_c"),
            humidity=str(d.get("humidity", "")),
            wind=str(d.get("wind", "")),
            source=str(d.get("source", "缓存")),
            updated_at=str(d.get("updated_at", "")),
        )


class WeatherClient:
    def __init__(self) -> None:
        self.session = requests.Session()
        self.session.trust_env = False  # bypass broken local proxy
        self.session.headers.update({"User-Agent": "InkMate-Desktop/1.0"})
        self._city_cache: dict[str, tuple[str, str]] = {}

    def fetch(
        self,
        provider: str,
        city: str,
        key: str = "",
        api_host: str = "https://devapi.qweather.com",
        location_id: str = "",
    ) -> WeatherInfo:
        if provider == "openmeteo":
            return self._fetch_openmeteo(city)
        return self._fetch_qweather(city, key, api_host, location_id)

    def _fetch_qweather(self, city: str, key: str, api_host: str, location_id: str = "") -> WeatherInfo:
        key = (key or "").strip()
        if not key:
            raise ValueError("尚未填写和风天气 API Key：请在“设置”页填入 Key 并保存，或临时切换为 Open-Meteo 免 Key 模式")
        city = (city or "").strip()
        if not city and not location_id:
            raise ValueError("请填写城市名称或 LocationID")

        host = (api_host or "https://devapi.qweather.com").strip().rstrip("/")
        if not host.startswith("http"):
            host = "https://" + host

        loc = location_id.strip()
        resolved_name = city
        if not loc:
            cache_key = f"{host}|{city}"
            if cache_key in self._city_cache:
                loc, resolved_name = self._city_cache[cache_key]
            else:
                if "devapi.qweather.com" in host or "api.qweather.com" in host:
                    geo_urls = [f"https://geoapi.qweather.com/geo/v2/city/lookup?location={city}&key={key}&lang=zh&number=1"]
                else:
                    # Custom API host (new QWeather console) serves both /v7 and /geo; fallback to public geoapi too.
                    geo_urls = [
                        f"{host}/geo/v2/city/lookup?location={city}&key={key}&lang=zh&number=1",
                        f"https://geoapi.qweather.com/geo/v2/city/lookup?location={city}&key={key}&lang=zh&number=1",
                    ]
                last_err = "城市查询失败"
                for u in geo_urls:
                    try:
                        r = self.session.get(u, timeout=12)
                        if r.status_code != 200:
                            last_err = f"城市查询 HTTP {r.status_code}（请检查 API 地址或 Key）"
                            continue
                        j = r.json()
                        if j.get("code") != "200" or not j.get("location"):
                            last_err = f"城市查询返回 code={j.get('code')}（未找到“{city}”或 Key 无权限）"
                            continue
                        loc = j["location"][0]["id"]
                        name = j["location"][0].get("name", city)
                        adm1 = j["location"][0].get("adm1", "")
                        resolved_name = f"{name}" if not adm1 or adm1 == name else f"{adm1}{name}"
                        self._city_cache[cache_key] = (loc, resolved_name)
                        break
                    except requests.RequestException as e:
                        last_err = f"城市查询网络异常：{e}"
                else:
                    raise RuntimeError(last_err + "。也可在“LocationID（可选）”直接填写如 101010100")

        now_url = f"{host}/v7/weather/now?location={loc}&key={key}&lang=zh"
        try:
            r = self.session.get(now_url, timeout=12)
        except requests.RequestException as e:
            raise RuntimeError(f"天气请求网络失败（直连）：{e}")
        if r.status_code != 200:
            raise RuntimeError(f"天气接口 HTTP {r.status_code}：请检查 Key 与 API Host（新用户需在控制台复制专属 Host）")
        j = r.json()
        if j.get("code") != "200" or "now" not in j:
            raise RuntimeError(f"天气接口返回 code={j.get('code')}（401/403 多为 Key 无效、域名未绑定或套餐无权限）")

        now = j["now"]
        tmin = tmax = None
        try:
            r3 = self.session.get(f"{host}/v7/weather/3d?location={loc}&key={key}&lang=zh", timeout=10)
            if r3.status_code == 200:
                j3 = r3.json()
                if j3.get("code") == "200" and j3.get("daily"):
                    tmin = int(round(float(j3["daily"][0]["tempMin"])))
                    tmax = int(round(float(j3["daily"][0]["tempMax"])))
        except Exception:
            pass

        import datetime as _dt
        return WeatherInfo(
            city=resolved_name or city,
            text=now.get("text", "未知"),
            icon_kind=qweather_icon_to_kind(now.get("icon", "101")),
            temp_c=int(round(float(now.get("temp", 0)))),
            feels_like_c=int(round(float(now.get("feelsLike", now.get("temp", 0))))),
            temp_min_c=tmin,
            temp_max_c=tmax,
            humidity=str(now.get("humidity", "")),
            wind=f"{now.get('windDir', '')}{now.get('windScale', '')}级",
            source="和风天气",
            updated_at=_dt.datetime.now().strftime("%H:%M"),
        )

    def _fetch_openmeteo(self, city: str) -> WeatherInfo:
        city = (city or "").strip()
        if not city:
            raise ValueError("请填写城市名称")
        try:
            r = self.session.get(
                "https://geocoding-api.open-meteo.com/v1/search",
                params={"name": city, "count": 1, "language": "zh", "format": "json"},
                timeout=15,
            )
            j = r.json()
            results = j.get("results") or []
            if not results:
                # English/pinyin retry hint
                raise RuntimeError(f"Open-Meteo 未找到城市“{city}”（可尝试拼音，如 Beijing）")
            g = results[0]
            lat, lon = g["latitude"], g["longitude"]
            resolved = g.get("name", city)
            r2 = self.session.get(
                "https://api.open-meteo.com/v1/forecast",
                params={
                    "latitude": lat,
                    "longitude": lon,
                    "current": "temperature_2m,relative_humidity_2m,apparent_temperature,weather_code,wind_speed_10m",
                    "daily": "temperature_2m_max,temperature_2m_min",
                    "timezone": "Asia/Shanghai",
                    "forecast_days": 1,
                },
                timeout=15,
            )
            j2 = r2.json()
            cur = j2["current"]
            daily = j2.get("daily", {})
            code = int(cur.get("weather_code", 0))
            text, kind = WMO_TEXT.get(code, ("多云", "partly"))
            import datetime as _dt
            return WeatherInfo(
                city=resolved,
                text=text,
                icon_kind=kind,
                temp_c=int(round(float(cur.get("temperature_2m", 20)))),
                feels_like_c=int(round(float(cur.get("apparent_temperature", cur.get("temperature_2m", 20))))),
                temp_min_c=int(round(float(daily["temperature_2m_min"][0]))) if daily.get("temperature_2m_min") else None,
                temp_max_c=int(round(float(daily["temperature_2m_max"][0]))) if daily.get("temperature_2m_max") else None,
                humidity=str(cur.get("relative_humidity_2m", "")),
                wind=f"风速{cur.get('wind_speed_10m', '')}km/h",
                source="Open-Meteo",
                updated_at=_dt.datetime.now().strftime("%H:%M"),
            )
        except requests.RequestException as e:
            raise RuntimeError(f"Open-Meteo 网络请求失败（直连）：{e}")
