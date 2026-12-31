"""Build a clean, self-contained release zip of the InkMate production package.

Excludes build caches (.pio, pc_app/build, __pycache__, .pytest_cache), scratch probe boards,
and intermediate layout artifacts while keeping the exact relative layout expected by KiCad
and the guides (e.g. hardware/lib relative to hardware/mainboard).
"""
from __future__ import annotations

import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ZIP_PATH = ROOT / "InkMate_完整打样生产包.zip"
PREFIX = "InkMate_完整打样生产包"

FILES: list[Path] = []


def add_file(rel: str) -> None:
    p = ROOT / rel
    if not p.exists():
        raise FileNotFoundError(f"Missing release file: {rel}")
    FILES.append(p)


def add_tree(rel_dir: str, predicate=None) -> None:
    base = ROOT / rel_dir
    for p in sorted(base.rglob("*")):
        if not p.is_file():
            continue
        rel_p = p.relative_to(base).as_posix()
        parts = rel_p.split("/")
        if any(part in ("__pycache__", ".pytest_cache", ".pio", "build") for part in parts):
            continue
        if rel_p.endswith((".pyc", ".pyo", ".tmp")):
            continue
        if predicate is not None and not predicate(rel_p):
            continue
        FILES.append(p)


def main() -> None:
    # Root docs
    add_file("README.md")
    add_file("BOM_全套采购清单.csv")
    for name in [
        "01_嘉立创下单与免费打板指南.md",
        "02_焊接与组装指南.md",
        "03_3D打印与参数脚本说明.md",
        "04_烧录与联调指南.md",
        "05_PC软件使用与开发说明.md",
    ]:
        add_file(f"docs/{name}")
    for img in ["exe_overview_demo.png", "src_todos.png", "src_settings_flash.png"]:
        add_file(f"docs/screenshots/{img}")

    # Hardware clean projects + self-contained lib
    for board in ("mainboard", "dock"):
        keep_names = {
            f"{board}.kicad_pro",
            f"{board}.kicad_prl",
            f"{board}.kicad_sch",
            f"{board}.kicad_pcb",
            f"{board}_gerber.zip",
            f"{board}_schematic.pdf",
            f"{board}_render_top.png",
            f"{board}_render_bottom.png",
            f"{board}_front-pos.csv",
            f"{board}_back-pos.csv",
            f"BOM_{board}.csv",
            "sym-lib-table",
            "fp-lib-table",
        }
        for name in keep_names:
            add_file(f"hardware/{board}/{name}")
    add_file("hardware/inkmate_params.py")
    add_file("hardware/lib/InkMate.kicad_sym")
    add_tree("hardware/lib/InkMate.pretty")

    # Enclosure
    add_tree("enclosure/stl")
    add_tree("enclosure/step")
    for p in sorted((ROOT / "enclosure").glob("preview_*.png")):
        add_file(p.relative_to(ROOT).as_posix())
    for name in ["build_enclosure.py", "render_previews.py", "interference_and_wall_report.json", "stl_watertight_report.json", "build_log.txt"]:
        add_file(f"enclosure/{name}")

    # Firmware (source + release binaries, no .pio cache)
    add_file("firmware/platformio.ini")
    add_tree("firmware/src")
    add_tree("firmware/include")
    add_tree("firmware/release")

    # PC software (source + exe + bundled esptool vendor + icon + tests)
    for p in sorted((ROOT / "pc_app").glob("*.py")):
        add_file(p.relative_to(ROOT).as_posix())
    add_tree("pc_app/tests", lambda r: r.endswith(".py"))
    add_tree("pc_app/vendor")
    add_file("pc_app/assets/icon.ico")
    add_file("pc_app/dist/InkMate.exe")
    add_file("run_app.py")
    add_file("scripts/package_firmware.py")
    add_file("scripts/make_release_zip.py")

    # De-duplicate preserving order
    seen = set()
    unique_files = []
    for p in FILES:
        if p not in seen:
            seen.add(p)
            unique_files.append(p)

    with zipfile.ZipFile(ZIP_PATH, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for p in unique_files:
            arcname = f"{PREFIX}/{p.relative_to(ROOT).as_posix()}"
            zf.write(p, arcname)

    with zipfile.ZipFile(ZIP_PATH) as zf:
        bad = zf.testzip()
        assert bad is None, f"Corrupt entry in zip: {bad}"
        total_uncompressed = sum(i.file_size for i in zf.infolist())
    size_mb = ZIP_PATH.stat().st_size / (1024 * 1024)
    print(f"Release zip created: {ZIP_PATH}")
    print(f"  entries: {len(unique_files)}, uncompressed: {total_uncompressed/1024/1024:.1f} MB, zip: {size_mb:.1f} MB")
    print(f"  integrity: OK")


if __name__ == "__main__":
    main()
