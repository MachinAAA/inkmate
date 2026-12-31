#!/usr/bin/env python3
"""Query LCSC product pages via curl and parse __NEXT_DATA__.

Usage:
  python scripts/lcsc_query.py code C16581 C84681 ...
  python scripts/lcsc_query.py search "TP4056 SOP-8"
"""
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CACHE = ROOT / ".research" / "lcsc_cache"
CACHE.mkdir(parents=True, exist_ok=True)


def fetch(url: str, cache_name: str | None = None) -> str:
    if cache_name:
        cp = CACHE / cache_name
        if cp.exists() and cp.stat().st_size > 10000:
            return cp.read_text(encoding="utf-8", errors="ignore")
    for attempt in range(4):
        r = subprocess.run(
            ["curl", "-sL", "--noproxy", "*", "--connect-timeout", "10", "--max-time", "40",
             "-A", "Mozilla/5.0 (Windows NT 10.0; Win64; x64)", url],
            capture_output=True,
        )
        text = r.stdout.decode("utf-8", errors="ignore")
        if r.returncode == 0 and "__NEXT_DATA__" in text:
            if cache_name:
                (CACHE / cache_name).write_text(text, encoding="utf-8")
            return text
    return text


def find_products(obj, out):
    if isinstance(obj, dict):
        if "productCode" in obj and isinstance(obj.get("productCode"), str) and obj["productCode"].startswith("C"):
            out.append(obj)
        for v in obj.values():
            find_products(v, out)
    elif isinstance(obj, list):
        for v in obj:
            find_products(v, out)


def summarize(p: dict) -> dict:
    prices = p.get("productPriceList") or p.get("prices") or []
    if isinstance(prices, list):
        norm_prices = []
        for it in prices[:4]:
            if isinstance(it, dict):
                norm_prices.append({k: it.get(k) for k in ("ladder", "startNumber", "number", "productPrice", "price", "usdPrice") if k in it})
        prices = norm_prices
    else:
        prices = []
    ds = p.get("productDatasheetUrl") or p.get("datasheetUrl") or p.get("pdfUrl") or ""
    if not ds and isinstance(p.get("productDocument"), list) and p["productDocument"]:
        doc = p["productDocument"][0]
        if isinstance(doc, dict):
            ds = doc.get("url") or doc.get("href") or ""
    return {
        "code": p.get("productCode"),
        "model": p.get("productModel"),
        "brand": p.get("brandNameEn") or p.get("brandName"),
        "package": p.get("encapStandard"),
        "stock": p.get("stockNumber"),
        "min_buy": p.get("minBuyNumber"),
        "catalog": p.get("catalogName") or p.get("parentCatalogName"),
        "datasheet": ds,
        "prices": prices,
        "intro": p.get("productIntroEn") or p.get("productNameEn"),
        "product_id": p.get("productId"),
    }


def get_code(code: str) -> list[dict]:
    html = fetch(f"https://www.lcsc.com/product-detail/{code}.html", f"{code}.html")
    m = re.search(r'<script id="__NEXT_DATA__"[^>]*>(.*?)</script>', html, re.S)
    if not m:
        return []
    data = json.loads(m.group(1))
    found = []
    find_products(data, found)
    # Prefer exact match with datasheet/stock fields
    exact = [p for p in found if p.get("productCode") == code]
    pool = exact or found
    uniq = {}
    for p in pool:
        s = summarize(p)
        key = (s["code"], s["package"], s["model"])
        if key not in uniq or (s["datasheet"] and not uniq[key]["datasheet"]):
            uniq[key] = s
    res = list(uniq.values())
    # Filter out completely unrelated codes
    return [r for r in res if r["code"] == code] or res[:3]


def search(kw: str) -> list[dict]:
    from urllib.parse import quote
    url = f"https://www.lcsc.com/search?q={quote(kw)}"
    html = fetch(url)
    m = re.search(r'<script id="__NEXT_DATA__"[^>]*>(.*?)</script>', html, re.S)
    if not m:
        return []
    data = json.loads(m.group(1))
    found = []
    find_products(data, found)
    seen = set()
    out = []
    for p in found:
        s = summarize(p)
        if s["code"] not in seen:
            seen.add(s["code"])
            out.append(s)
    return out


if __name__ == "__main__":
    mode = sys.argv[1]
    if mode == "code":
        for c in sys.argv[2:]:
            res = get_code(c)
            print(json.dumps(res, ensure_ascii=False, indent=1))
    elif mode == "search":
        for kw in sys.argv[2:]:
            print(f"=== SEARCH: {kw} ===")
            res = search(kw)
            print(json.dumps(res[:12], ensure_ascii=False, indent=1))
