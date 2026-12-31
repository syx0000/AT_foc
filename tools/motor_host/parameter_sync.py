"""Read, compare and apply RS485 parameters over the existing line-based CLI.

Each generator yields one command, then consumes complete reply lines. A yield
of None waits for another line of the same reply. Never execute pasted text.
"""
from __future__ import annotations

from dataclasses import dataclass
import re


# Only these fields may appear in a generated 'motor param set' command.
LIMITS = {
    "pole_pairs": (1, 64),
    "phase_resistance_mohm": (1, 100000),
    "direct_inductance_uh": (1, 1000000),
    "quadrature_inductance_uh": (1, 1000000),
    "current_loop_bandwidth_hz": (1, 2000),
    "current_d_kp_q15": (0, 2147483647),
    "current_q_kp_q15": (0, 2147483647),
    "current_ki_q15": (0, 2147483647),
    "speed_kp_q20": (0, 2147483647),
    "speed_ki_q20": (0, 2147483647),
    "hall_delay_us": (0, 1000),
    "flux_linkage_uwb": (1, 1000000),
    "speed_maximum_rpm": (1, 4399),
    "speed_acceleration_rpm_per_s": (1, 1000000),
    "speed_current_limit_ma": (1, 65900),
    "startup_align_ma": (1, 24999),
    "startup_align_ms": (250, 2000),
    "startup_if_max_ma": (1, 24999),
    "startup_ramp_mhz_s": (1000, 100000),
    "startup_timeout_ms": (3000, 15000),
    "offset_iq_ma": (1, 24999),
    "offset_voltage_pct": (1, 57),
    "offset_voltage_mv": (100, 27700),
    "offset_settle_ms": (100, 10000),
    "offset_measure_ms": (100, 10000),
    "flux_iq_ma": (1, 24999),
    "flux_voltage_pct": (1, 57),
    "flux_voltage_mv": (100, 27700),
    "flux_settle_ms": (100, 10000),
    "flux_measure_ms": (100, 10000),
    "hall_scan_mv": (100, 4800),
    "hall_scan_mhz": (1000, 20000),
    "stall_speed_rpm": (1, 500),
    "stall_time_ms": (100, 10000),
    "speed_deceleration_rpm_per_s": (1, 1000000),
    "speed_startup_iq_slew_ma_s": (1000, 1000000),
    "speed_inertia_nkg_m2": (0, 2147483647),
    "speed_pi_bandwidth_hz": (1, 30),
    "speed_dob_gain_permille": (0, 500),
    "speed_dob_bandwidth_hz": (1, 50),
    "speed_dob_limit_ma": (0, 10000),
}
PROTECTED = frozenset({
    "can_node_id", "encoder_electrical_zero_u16", "hall_rotor_offset_u16",
    "hall_next", "hall_angle", "direction_inverted",
})
ALIASES = {
    "rs_mohm": ("phase_resistance_mohm",),
    "ld_uh": ("direct_inductance_uh",),
    "lq_uh": ("quadrature_inductance_uh",),
    "bandwidth_hz": ("current_loop_bandwidth_hz",),
    "current_pi_q15": ("current_d_kp_q15", "current_q_kp_q15", "current_ki_q15"),
    "speed_pi_q20": ("speed_kp_q20", "speed_ki_q20"),
    "hall_offset_u16": ("hall_rotor_offset_u16",),
}


def parse_text(text):
    """Accept a complete 'motor params active' dump or a subset of name=value pairs."""
    if len(text) > 32768:
        raise ValueError("参数文本过长，请只粘贴一组活动参数")
    values = {}
    for line in text.strip().splitlines():
        line = line.strip()
        if not line or re.fullmatch(r"```(?:text|plaintext)?", line):
            continue
        line = re.sub(r"^(?:>\s*)?motor params active(?:\s+|$)", "", line)
        line = re.sub(r"^OK params active(?:\s+|$)", "", line)
        for token in line.split():
            key, _, data = token.partition("=")
            names = ALIASES.get(key, (key,))
            if key not in ALIASES and key not in LIMITS and key not in PROTECTED:
                raise ValueError(f"无法识别 {key}，请粘贴 motor params active 回显")
            parts = data.split("/")
            table = key in ("hall_next", "hall_angle")
            if (len(parts) != (6 if table else len(names))
                    or any(not re.fullmatch(r"[0-9]{1,10}", part) for part in parts)):
                raise ValueError(f"{key} 数值或分组格式不正确")
            numbers = tuple(map(int, parts))
            for name, value in zip(names, (numbers,) if table else numbers):
                if name in values:
                    raise ValueError(f"参数重复出现，{name}")
                values[name] = value
    if not values:
        raise ValueError("请粘贴活动参数文本")
    return values


@dataclass(frozen=True)
class Plan:
    current: dict
    changes: dict[str, tuple[int, int]]
    skipped: tuple[str, ...]
    storage: tuple[int, int]


def _validate(values):
    for name, value in values.items():
        if name in LIMITS:
            low, high = LIMITS[name]
            if not low <= value <= high:
                raise ValueError(f"{name} 超出范围 {low}～{high}")
    if values.get("startup_ramp_mhz_s", 0) % 1000:
        raise ValueError("startup_ramp_mhz_s 必须是 1000 的整数倍")


def _expect(command, expected):
    line = yield command
    if line != expected:
        raise ValueError(f"{command} 应答不符，收到 {line[:150]}")


def _ready():
    line = yield "status"
    fields = dict(part.split("=", 1) for part in line.split() if "=" in part)
    if (not line.startswith("OK motor=1 ") or fields.get("motor_fault") != "none(0)"
            or fields.get("current", "0") != "0" or fields.get("speed_ctrl", "0").split("/")[0] != "0"):
        raise ValueError(f"目标板未确认停机就绪，请检查电机状态。{line[:100]}")


def _storage():
    line = yield "motor params storage"
    match = re.fullmatch(r"OK storage source=([012]) sequence=([0-9]+) slot_a=([01]) slot_b=([01])", line)
    if not match:
        raise ValueError(f"Flash 状态异常，{line[:120]}")
    source, sequence, a, b = map(int, match.groups())
    if (source == 0 and (a or b or sequence)) or (source == 1 and not a) or (source == 2 and not b):
        raise ValueError("Flash 参数槽状态不一致")
    return source, sequence


def _read(kind):
    yield from _expect(f"motor params {kind}", f"OK params {kind}")
    lines = []
    for _ in range(64):
        line = yield None
        if line.startswith(("ERR", "OK ")) or "=" not in line:
            raise ValueError(f"参数回显中断，{line[:120]}")
        lines.append(line)
        if "hall_angle=" in line:
            values = parse_text("\n".join(lines))
            if not {"pole_pairs", "can_node_id", "direction_inverted", "hall_next", "hall_angle"} <= values.keys():
                raise ValueError("目标板回显不完整，无法核对受保护参数")
            return values
    raise ValueError("参数回显没有结束标记")


def _snapshot():
    yield from _ready()
    line = yield "motor commissioning diff"
    if line != "OK diff none":
        raise ValueError(f"无法确认候选区为空，请先处理原有候选参数。{line[:100]}")
    current = yield from _read("active")
    storage = yield from _storage()
    return current, storage


def preview(text):
    wanted = parse_text(text)
    _validate(wanted)
    current, storage = yield from _snapshot()
    changes = {}
    skipped = []
    for name, value in wanted.items():
        if name not in LIMITS:
            skipped.append(name)
        elif name not in current:
            raise ValueError(f"目标固件未回显 {name}，无法同步")
        elif current[name] != value:
            changes[name] = (current[name], value)
    return Plan(current, changes, tuple(skipped), storage)


def _verify(expected, actual, label):
    for name in expected.keys() | actual.keys():
        if expected.get(name) != actual.get(name):
            raise ValueError(f"{label}回读不一致，{name} 期望 {expected.get(name)}，收到 {actual.get(name)}")


def apply(plan):
    """Recheck the preview and require each acknowledgement before advancing."""
    if not plan.changes:
        return "没有差异，未写入 Flash。"
    current, storage = yield from _snapshot()
    if current != plan.current or storage != plan.storage:
        raise ValueError("板端活动参数或 Flash 记录已变化，请重新预览")
    expected = current.copy()
    for name, (old, new) in plan.changes.items():
        if name not in LIMITS or current.get(name) != old:
            raise ValueError(f"禁止更新 {name}，请重新预览")
        expected[name] = new
    _validate({name: expected[name] for name in plan.changes})
    try:
        for name, (_, new) in plan.changes.items():
            yield from _expect(f"motor param set {name} {new}", f"OK candidate {name}={new}")
        _verify(expected, (yield from _read("candidate")), "候选参数")
        yield from _ready()
    except ValueError as exc:
        raise ValueError(f"{exc}。未接受或保存，请检查候选参数。") from exc
    reply = yield "motor commissioning accept"
    if reply == "ERR candidate_applied_but_runtime_reload_failed":
        raise ValueError("候选已进入 RAM，但控制器重载失败。未保存，请保持停机并检查活动参数。")
    if reply != "OK candidate applied to runtime parameter manager":
        raise ValueError(f"未确认接受候选，未发送保存命令。{reply[:120]}")
    try:
        _verify(expected, (yield from _read("active")), "活动参数")
        yield from _expect("motor commissioning save", "OK active parameters saved to flash")
        source, sequence = yield from _storage()
        if source != (2 if storage[0] == 1 else 1) or sequence != ((storage[1] + 1) & 0xFFFFFFFF):
            raise ValueError("Flash 槽位或记录序号未按预期更新")
        _verify(expected, (yield from _read("active")), "保存后的活动参数")
    except ValueError as exc:
        raise ValueError(f"{exc}。参数已在 RAM 生效，未能确认保存结果，请核对存储状态。") from exc
    result = f"已同步 {len(plan.changes)} 项并核对活动参数。Flash 槽 {'AB'[source-1]}，序号 {sequence}。"
    if "pole_pairs" in plan.changes:
        result += "极对数已更新，原电角度零位未改。运行前请重新标定并保存电角度零位。"
    return result
