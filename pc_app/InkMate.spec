# -*- mode: python ; coding: utf-8 -*-
from PyInstaller.utils.hooks import collect_submodules

hiddenimports = ['PySide6.QtMultimedia', 'serial.tools.list_ports', 'requests']
hiddenimports += collect_submodules('esptool')
hiddenimports += collect_submodules('esptool.targets')


a = Analysis(
    ['D:/prowork/2026-12-29-20-39-26/run_app.py'],
    pathex=['D:/prowork/2026-12-29-20-39-26', 'D:/prowork/2026-12-29-20-39-26/pc_app/vendor'],
    binaries=[],
    datas=[('D:/prowork/2026-12-29-20-39-26/pc_app/vendor/esptool/targets/stub_flasher', 'esptool/targets/stub_flasher'), ('D:/prowork/2026-12-29-20-39-26/firmware/release', 'firmware')],
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='InkMate',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=['D:/prowork/2026-12-29-20-39-26/pc_app/assets/icon.ico'],
)
