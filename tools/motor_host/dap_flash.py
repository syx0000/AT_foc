"""AT32F456CEU7 programming. Only accept main flash, never unlock the device."""
from __future__ import annotations

import io
import os
from pathlib import Path
import sys

PACK = "ArteryTek.AT32F45x_DFP.2.0.0.pack"
TARGET = "AT32F456CEU7"
SWD_CLOCKS_HZ = (100_000, 500_000, 1_000_000, 2_000_000, 4_000_000,
                 5_000_000, 8_000_000, 10_000_000)
VERIFY_BLOCK_SIZE = 1024
RETRY_BLOCK_SIZE = 128
RETRY_CLOCK_HZ = 2_000_000


def clock_label(hz: int) -> str:
    return f"{hz // 1_000_000} MHz" if hz % 1_000_000 == 0 else f"{hz / 1000:g} kHz"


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
        from pyocd.probe.pydapaccess.dap_access_api import DAPAccessIntf
        from pyocd.probe.pydapaccess.interface.hidapi_backend import HidApiUSB
        interface = probe._link._interface
        if isinstance(interface, HidApiUSB):
            def read():
                data = interface.device.read(interface.packet_size, 5000)
                if not data:
                    raise DAPAccessIntf.DeviceError("DAP 响应超时")
                return bytes(data)
            interface.read = read


def _program(session, segments, status, progress):
    from pyocd.flash.loader import MemoryLoader
    status("擦除涉及的扇区并写入 Flash…")
    loader = MemoryLoader(session, chip_erase="sector", keep_unwritten=True,
                          progress=lambda value: progress(int(value * 75)))
    for address, data in segments:
        loader.add_data(address, data)
    loader.commit()


class _ReadbackError(RuntimeError):
    """A transport failure during verification, never a data mismatch."""


def _verify(target, segments, status, progress, base, block_size):
    from pyocd.core.exceptions import ProbeError, TransferError
    from pyocd.probe.pydapaccess.dap_access_api import DAPAccessIntf

    status(f"正在读回校验，每块最多 {block_size} 字节…")
    progress(base)
    total = sum(len(data) for _, data in segments)
    done = 0
    start = segments[0][0]
    try:
        target.flush()
        for address, data in segments:
            for offset in range(0, len(data), block_size):
                chunk = data[offset:offset + block_size]
                start = address + offset
                actual = bytes(target.read_memory_block8(start, len(chunk)))
                if len(actual) != len(chunk):
                    raise _ReadbackError(f"0x{start:08X} 读回长度错误，期望 {len(chunk)}，收到 {len(actual)}")
                if actual != chunk:
                    i = next(i for i, value in enumerate(actual) if value != chunk[i])
                    raise ValueError(f"校验不一致，地址 0x{start+i:08X}，"
                                     f"HEX 0x{chunk[i]:02X}，Flash 0x{actual[i]:02X}")
                done += len(chunk)
                progress(base + done * (99 - base) // total)
    except (TransferError, ProbeError, DAPAccessIntf.DeviceError, OSError) as exc:
        raise _ReadbackError(f"0x{start:08X} 读回通信失败，{exc}") from exc


def _open_session(uid, frequency, status):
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
    status(f"连接 {probe.description} · SWD {clock_label(frequency)}…")
    # Some CMSIS-DAP probes return stale responses with multiple USB packets in flight.
    return FlashSession(probe, target_override=TARGET.lower(), pack=str(pack_path()),
                        options={"cmsis_dap.limit_packets": True,
                                 "cmsis_dap.deferred_transfers": False},
                        no_config=True, frequency=frequency, dap_protocol="swd",
                        auto_unlock=False, resume_on_disconnect=False,
                        connect_mode="halt", project_dir=os.getcwd())


def flash(uid, frequency, segments, status, progress, *, verify_only=False):
    if not 0 < frequency <= max(SWD_CLOCKS_HZ):
        raise ValueError("SWD 时钟必须大于 0 且不超过 10 MHz")
    if not segments or not all(data for _, data in segments):
        raise ValueError("HEX 没有有效数据")
    base = 0 if verify_only else 75
    for retry in (False, True):
        clock = min(frequency, RETRY_CLOCK_HZ) if retry else frequency
        try:
            with _open_session(uid, clock, status) as session:
                if not verify_only and not retry:
                    _program(session, segments, status, progress)
                _verify(session.target, segments, status, progress, base,
                        RETRY_BLOCK_SIZE if retry else VERIFY_BLOCK_SIZE)
                status("校验通过，正在复位运行…")
                session.target.reset()
            progress(100)
            return
        except _ReadbackError as exc:
            if retry:
                raise RuntimeError(f"{exc}。校验未完成，请退出其他调试工具、检查探针连接并降低 SWD 时钟后重试。") from exc
            status(f"{exc}。将重连同一探针，从头校验一次，不擦写 Flash。")
