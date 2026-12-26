# -*- mode: python ; coding: utf-8 -*-


from pathlib import Path
import sys
sys.path.insert(0, SPECPATH)
from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs, collect_entry_point, collect_submodules
from dap_flash import pack_path

datas = [(str(pack_path()), '.')]
hidden = collect_submodules('pkg_resources._vendor')
for group in ('pyocd.probe', 'pyocd.rtos'):
    metadata, modules = collect_entry_point(group)
    datas += metadata
    hidden += modules
for package in ('pyocd', 'libusb_package', 'capstone'):
    datas += collect_data_files(package)

a = Analysis(
    [str(Path(SPECPATH) / 'motor_host.py')],
    pathex=[],
    binaries=collect_dynamic_libs('libusb_package') + collect_dynamic_libs('capstone'),
    datas=datas,
    hiddenimports=hidden + ['hid', 'usb.backend.libusb1'],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=['cmsis_pack_manager'],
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
    name='AT_foc_hall_MotorHost',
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
)
