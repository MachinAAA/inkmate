"""PyInstaller build script for InkMate.exe (one-file, windowed, bundled firmware + esptool)."""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
PC_APP = ROOT / "pc_app"


def make_icon_files() -> Path:
    ico_path = PC_APP / "assets" / "icon.ico"
    img = Image.new("RGBA", (256, 256), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([16, 16, 240, 240], radius=56, fill=(255, 250, 243, 255), outline=(230, 131, 59, 255), width=12)
    d.rectangle([48, 48, 208, 152], fill=(40, 38, 35, 255))
    d.rectangle([64, 64, 186, 76], fill=(255, 255, 255, 255))
    d.rectangle([64, 92, 162, 104], fill=(255, 255, 255, 255))
    d.rectangle([64, 120, 130, 132], fill=(255, 255, 255, 255))
    d.ellipse([168, 168, 224, 224], fill=(230, 131, 59, 255))
    img.save(ico_path, format="ICO", sizes=[(16, 16), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    return ico_path


def main() -> None:
    ico = make_icon_files()
    dist_dir = PC_APP / "dist"
    build_dir = PC_APP / "build"
    dist_dir.mkdir(exist_ok=True)

    env = dict(os.environ)
    env["PYTHONPATH"] = str(ROOT) + os.pathsep + str(ROOT / "pc_app" / "vendor") + os.pathsep + str(ROOT / ".tools" / "py_patches") + os.pathsep + env.get("PYTHONPATH", "")

    args = [
        sys.executable,
        "-m", "PyInstaller",
        "--noconfirm",
        "--clean",
        "--windowed",
        "--onefile",
        "--name", "InkMate",
        "--icon", str(ico),
        "--paths", str(ROOT),
        "--paths", str(PC_APP / "vendor"),
        "--collect-submodules", "esptool",
        "--collect-submodules", "esptool.targets",
        "--add-data", f"{PC_APP / 'vendor' / 'esptool' / 'targets' / 'stub_flasher'};esptool/targets/stub_flasher",
        "--add-data", f"{ROOT / 'firmware' / 'release'};firmware",
        "--hidden-import", "PySide6.QtMultimedia",
        "--hidden-import", "serial.tools.list_ports",
        "--hidden-import", "requests",
        "--distpath", str(dist_dir),
        "--workpath", str(build_dir),
        "--specpath", str(PC_APP),
        str(ROOT / "run_app.py"),
    ]
    print("Running PyInstaller...")
    subprocess.run(args, cwd=str(ROOT), env=env, check=True)
    exe = dist_dir / "InkMate.exe"
    print(f"Built: {exe} ({exe.stat().st_size / 1024 / 1024:.1f} MB)")


if __name__ == "__main__":
    main()
