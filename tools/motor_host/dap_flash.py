"""AT32F456CEU7 programming. Only accept main flash, never unlock the device."""
from __future__ import annotations

import io
import os
from pathlib import Path
import sys

PACK = "ArteryTek.AT32F45x_DFP.2.0.0.pack"
TARGET = "AT32F456CEU7"


def pack_path() -> Path:
    path = Path(__file__).with_name(PACK)
    if not path.is_file() and not getattr(sys, "frozen", False):
        path = Path(os.environ.get("AT32_DFP_PACK", rf"C:\Keil_v5\ARM\PACK\.Download\{PACK}"))
    if not path.is_file():
        raise FileNotFoundError(f"找不到芯片包 {PACK}")
    return path


def read_hex(path: Path):
    from intelhex import IntelHex
    if path.suffix.lower() != ".hex" or path.stat().st_size > 8 * 1024 * 1024:
        raise ValueError("请选择不超过 8 MB 的 Intel HEX 文件")
    text = path.read_text(encoding="ascii").strip()
    if [i for i, line in enumerate(text.splitlines()) if line[7:9] == "01"] != [len(text.splitlines()) - 1]:
        raise ValueError("HEX 文件缺少结束记录或包含多份镜像")
    image = IntelHex(io.StringIO(text))
    if not len(image) or image.minaddr() < 0x08000000 or image.maxaddr() >= 0x08080000:
        raise ValueError("HEX 为空或超出主 Flash 地址范围 0x08000000–0x0807FFFF")
    return [(a, image.tobinstr(start=a, end=b - 1)) for a, b in image.segments()]


def probes():
    from pyocd.core.helpers import ConnectHelper
    return ConnectHelper.get_all_connected_probes(blocking=False, unique_id="cmsisdap:")


def check_backend():
    """Offline packaging check. Enumerate USB without opening a target session."""
    from pyocd.target import TARGET as targets
    from pyocd.target.pack.pack_target import PackTargets
    from pyocd.flash.loader import MemoryLoader
    from intelhex import IntelHex
    import hid
    import libusb_package
    if not libusb_package.get_libusb1_backend():
        raise RuntimeError("libusb 初始化失败")
    PackTargets.populate_targets_from_pack(str(pack_path()))
    region = targets[TARGET.lower()]._pack_device.memory_map.get_boot_memory()
    if region.start != 0x08000000 or region.length != 0x80000 or not region.flm:
        raise RuntimeError("AT32 Flash 算法加载失败")
    probes()


def configure_probe(probe):
    # pyOCD 0.36 uses unbounded HID reads on Windows. Bound only this probe's reads.
    if sys.platform == "win32":
        from pyocd.probe.pydapaccess.interface.hidapi_backend import HidApiUSB
        interface = probe._link._interface
        if isinstance(interface, HidApiUSB):
            def read():
                data = interface.device.read(interface.packet_size, 5000)
                if not data:
                    raise TimeoutError("DAP 响应超时，请退出其他调试工具并重新插拔探针")
                return bytes(data)
            interface.read = read


def write_verify(session, segments, status, progress):
    from pyocd.flash.loader import MemoryLoader
    target = session.target
    status("擦除涉及的扇区并写入 Flash…")
    loader = MemoryLoader(session, chip_erase="sector", keep_unwritten=True,
                          progress=lambda value: progress(int(value * 75)))
    for address, data in segments:
        loader.add_data(address, data)
    loader.commit()
    status("正在读回校验…")
    total = sum(len(data) for _, data in segments)
    done = 0
    for address, data in segments:
        for offset in range(0, len(data), 4096):
            chunk = data[offset:offset + 4096]
            start = address + offset
            if bytes(target.read_memory_block8(start, len(chunk))) != chunk:
                raise ValueError(f"读回校验失败，数据块起始地址 0x{start:08X}")
            done += len(chunk)
            progress(75 + done * 24 // total)
    status("校验通过，正在复位运行…")
    target.reset()
    progress(100)


def flash(uid, frequency, segments, status, progress):
    from pyocd.core.session import Session

    class FlashSession(Session):
        def _load_user_script(self):
            # Ignore unrelated pyocd_user.py files in the launch directory.
            pass

    matches = [probe for probe in probes() if probe.unique_id == uid]
    if len(matches) != 1:
        raise RuntimeError("所选探针已断开或序列号重复，请只连接一支探针后刷新")
    probe = matches[0]
    configure_probe(probe)
    status(f"连接 {probe.description} · SWD {frequency // 1000} kHz…")
    with FlashSession(probe, target_override=TARGET.lower(), pack=str(pack_path()),
                      no_config=True, frequency=frequency, dap_protocol="swd",
                      auto_unlock=False, resume_on_disconnect=False,
                      connect_mode="halt", project_dir=os.getcwd()) as session:
        write_verify(session, segments, status, progress)
