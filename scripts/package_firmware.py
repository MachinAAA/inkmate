"""Package ESP32-S3 firmware binaries and build a single merged 8MB flash image.

Flash layout (ESP32-S3 Arduino, 8MB QIO + OPI PSRAM):
  0x00000  bootloader.bin
  0x08000  partitions.bin (default_8MB.csv)
  0x0E000  boot_app0.bin
  0x10000  firmware.bin
The merged image is padded with 0xFF up to 0x110000 (or end of app).
"""
from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD_DIR = ROOT / "firmware" / ".pio" / "build" / "inkmate_s3"
PIO_CORE = ROOT / ".tools" / "pio"
BOOT_APP0 = PIO_CORE / "packages" / "framework-arduinoespressif32" / "tools" / "partitions" / "boot_app0.bin"
OUT_DIR = ROOT / "firmware" / "release"

SEGMENTS = [
    (0x0000, "bootloader.bin"),
    (0x8000, "partitions.bin"),
    (0xE000, "boot_app0.bin"),
    (0x10000, "firmware.bin"),
]


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    images: dict[str, bytes] = {}
    for _, name in SEGMENTS:
        if name == "boot_app0.bin":
            src = BOOT_APP0
        else:
            src = BUILD_DIR / name
        if not src.exists():
            raise FileNotFoundError(f"Missing firmware segment: {src}")
        data = src.read_bytes()
        images[name] = data
        shutil.copy2(src, OUT_DIR / name)

    end = max(off + len(images[name]) for off, name in SEGMENTS)
    merged = bytearray(b"\xFF" * end)
    for off, name in SEGMENTS:
        data = images[name]
        merged[off : off + len(data)] = data

    merged_name = "inkmate_merged_8mb.bin"
    (OUT_DIR / merged_name).write_bytes(merged)

    meta = {
        "version": "InkMate-1.0",
        "chip": "esp32s3",
        "flash_size": "8MB",
        "flash_mode": "dio/qio (QIO hardware, esptool -fm dio works for boot, or keep -fm qio)",
        "flash_freq": "80m",
        "baud": 460800,
        "segments": {hex(off): name for off, name in SEGMENTS},
        "merged_file": merged_name,
        "merged_bytes": len(merged),
        "sha256": {name: hashlib.sha256(data).hexdigest() for name, data in images.items()},
        "sha256_merged": hashlib.sha256(bytes(merged)).hexdigest(),
    }
    (OUT_DIR / "manifest.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Packaged to {OUT_DIR}")
    print(f"  merged {merged_name}: {len(merged)} bytes, sha256={meta['sha256_merged'][:16]}...")


if __name__ == "__main__":
    main()
