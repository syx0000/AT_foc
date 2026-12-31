"""Offline tests for serial import. No serial device or Qt event loop required."""
import unittest

import parameter_sync as sync


SAMPLE = """pole_pairs=5 direction_inverted=1 rs_mohm=75 ld_uh=94 lq_uh=74 bandwidth_hz=300
current_pi_q15=5806/4571/290 speed_pi_q20=97733/400 hall_offset_u16=65509 hall_delay_us=75 flux_linkage_uwb=4518
speed_maximum_rpm=4000 speed_acceleration_rpm_per_s=200000 speed_current_limit_ma=65900
startup_align_ma=10000
startup_align_ms=250
startup_if_max_ma=10000
startup_ramp_mhz_s=20000
startup_timeout_ms=3000
offset_iq_ma=10000
offset_voltage_pct=30
offset_voltage_mv=8400
offset_settle_ms=2000
offset_measure_ms=4000
flux_iq_ma=10000
flux_voltage_pct=30
flux_voltage_mv=8400
flux_settle_ms=2000
flux_measure_ms=4000
hall_scan_mv=1200
hall_scan_mhz=5000
stall_speed_rpm=30
stall_time_ms=1000
can_node_id=1
speed_deceleration_rpm_per_s=90000
speed_startup_iq_slew_ma_s=1000000
speed_inertia_nkg_m2=600000
speed_pi_bandwidth_hz=8
speed_dob_gain_permille=500
speed_dob_bandwidth_hz=20
speed_dob_limit_ma=5000
hall_next=5/3/1/6/4/2 hall_angle=62430/37577/49680/16592/5004/29856"""
TARGET = (SAMPLE.replace("can_node_id=1", "can_node_id=42")
          .replace("direction_inverted=1", "direction_inverted=0")
          .replace("hall_offset_u16=65509", "hall_offset_u16=314")
          .replace("5/3/1/6/4/2", "3/6/2/5/1/4")
          .replace("62430/37577/49680/16592/5004/29856", "16360/39216/28539/61437/6369/49271"))
READY = "OK motor=1 motor_fault=none(0) speed_ctrl=0/0 current=0"
ACCEPT = "motor commissioning accept"
SAVE = "motor commissioning save"


def snapshot(text=TARGET, source=1, seq=115):
    return [READY, "OK diff none", "OK params active", *text.splitlines(),
            f"OK storage source={source} sequence={seq} slot_a=1 slot_b=1"]


def drive(operation, replies, log):
    try:
        command = next(operation)
        if command:
            log.append(command)
        for reply in replies:
            command = operation.send(reply)
            if command:
                log.append(command)
    except StopIteration as done:
        return done.value
    raise AssertionError(f"missing reply to {log[-1]}")


class SyncTests(unittest.TestCase):
    def test_full_dump_preserves_individual_settings_and_splits_pi(self):
        text = "> motor params active\r\n\r\nOK params active\r\n" + SAMPLE + "\nencoder_electrical_zero_u16=999"
        board = (TARGET.replace("pole_pairs=5", "pole_pairs=4")
                 .replace("stall_speed_rpm=30", "stall_speed_rpm=25")
                 .replace("stall_time_ms=1000", "stall_time_ms=800")
                 .replace("5806/4571/290", "5361/4497/285")
                 .replace("97733/400", "18000/180").replace("hall_delay_us=75", "hall_delay_us=35"))
        log = []
        plan = drive(sync.preview(text), snapshot(board), log)
        self.assertEqual(log, ["status", "motor commissioning diff", "motor params active", "motor params storage"])
        self.assertEqual(set(plan.skipped), sync.PROTECTED)
        self.assertEqual(plan.changes, {
            "pole_pairs": (4, 5), "stall_speed_rpm": (25, 30), "stall_time_ms": (800, 1000),
            "current_d_kp_q15": (5361, 5806), "current_q_kp_q15": (4497, 4571),
            "current_ki_q15": (285, 290), "speed_kp_q20": (18000, 97733),
            "speed_ki_q20": (180, 400), "hall_delay_us": (35, 75),
        })
        replies = snapshot(board) + [f"OK candidate {k}={v}" for k, (_, v) in plan.changes.items()]
        replies += ["OK params candidate", *TARGET.splitlines(), READY,
                    "OK candidate applied to runtime parameter manager", "OK params active",
                    *TARGET.splitlines(), "OK active parameters saved to flash",
                    "OK storage source=2 sequence=116 slot_a=1 slot_b=1", "OK params active", *TARGET.splitlines()]
        log.clear()
        result = drive(sync.apply(plan), replies, log)
        self.assertIn("116", result)
        self.assertIn("重新标定", result)
        self.assertEqual([s for s in log if s.startswith("motor param set ")],
                         [f"motor param set {k} {v}" for k, (_, v) in plan.changes.items()])
        self.assertEqual(log[-5:], [ACCEPT, "motor params active", SAVE, "motor params storage", "motor params active"])

    def test_no_changes_no_flash_write(self):
        plan = drive(sync.preview(SAMPLE), snapshot(), [])
        self.assertFalse(plan.changes)
        log = []
        drive(sync.apply(plan), [], log)
        self.assertFalse(log)

    def test_partial_input_and_aliases(self):
        plan = drive(sync.preview("rs_mohm=80 ld_uh=95 lq_uh=77 bandwidth_hz=280"), snapshot(), [])
        self.assertEqual(set(plan.changes), {"phase_resistance_mohm", "direct_inductance_uh",
                                             "quadrature_inductance_uh", "current_loop_bandwidth_hz"})
        self.assertEqual(sync.LIMITS.keys(), sync.parse_text(SAMPLE).keys() - sync.PROTECTED)
        self.assertTrue(all(len(name) <= 31 for name in sync.LIMITS))

    def test_pole_pairs_and_stall_limits(self):
        for key, low, high in (("pole_pairs", 1, 64), ("stall_speed_rpm", 1, 500),
                               ("stall_time_ms", 100, 10000)):
            for value in (low, high):
                plan = drive(sync.preview(f"{key}={value}"), snapshot(), [])
                self.assertEqual(plan.changes, {key: (plan.current[key], value)})
            for value in (low - 1, high + 1):
                with self.assertRaisesRegex(ValueError, key):
                    next(sync.preview(f"{key}={value}"))

    def test_bad_text_rejected_before_any_query(self):
        for text in ("", "OK params active", "motor commissioning save", "speed start 100",
                     "rs_mohm=80 phase_resistance_mohm=90", "speed_pi_q20=50/10/20", "current_pi_q15=9/9",
                     "rs_mohm=1;reset", "speed_acceleration_rpm_per_s=1000001", "speed_kp_q20=-8",
                     "speed_current_limit_ma=66000", "startup_ramp_mhz_s=12345", "unknown=1"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                next(sync.preview(text))

    def test_readonly_preflight(self):
        for replies in (["OK motor=4 motor_fault=none(0)"], [READY.replace("current=0", "current=1")],
                        [READY, "OK diff"], snapshot(TARGET.replace("pole_pairs=5 ", "")),
                        snapshot(TARGET.replace("speed_dob_limit_ma=5000\n", ""))):
            log = []
            with self.assertRaises(ValueError):
                drive(sync.preview(SAMPLE), replies, log)
            self.assertFalse(any(cmd.startswith("motor param set") for cmd in log))

    def test_changed_target_or_parameter_ack_never_accepted(self):
        plan = drive(sync.preview("hall_delay_us=65"), snapshot(), [])
        for replies in (snapshot(seq=116), snapshot(SAMPLE), snapshot() + ["ERR 3 invalid_parameter"],
                        snapshot() + ["OK candidate hall_delay_us=76"],
                        snapshot() + ["OK candidate hall_delay_us=65", "OK params candidate", *TARGET.splitlines()]):
            log = []
            with self.assertRaises(ValueError):
                drive(sync.apply(plan), replies, log)
            self.assertNotIn(ACCEPT, log)
            self.assertNotIn(SAVE, log)

    def test_accept_and_save_failures_never_report_success(self):
        plan = drive(sync.preview("hall_delay_us=65"), snapshot(), [])
        new = TARGET.replace("hall_delay_us=75", "hall_delay_us=65").splitlines()
        before = snapshot() + ["OK candidate hall_delay_us=65", "OK params candidate", *new, READY]
        accepted = before + ["OK candidate applied to runtime parameter manager", "OK params active"]
        saved = accepted + new + ["OK active parameters saved to flash"]
        for replies, saves in (
                (before + ["ERR candidate_applied_but_runtime_reload_failed"], 0),
                (accepted + TARGET.splitlines(), 0),
                (accepted + new + ["ERR parameter_save_requires_ready_pwm_off_or_flash_failed"], 1),
                (saved + ["OK storage source=1 sequence=115 slot_a=1 slot_b=1"], 1),
                (saved + ["OK storage source=2 sequence=116 slot_a=1 slot_b=1",
                          "OK params active", *TARGET.splitlines()], 1)):
            log = []
            with self.assertRaises(ValueError):
                drive(sync.apply(plan), replies, log)
            self.assertEqual(log.count(SAVE), saves)
