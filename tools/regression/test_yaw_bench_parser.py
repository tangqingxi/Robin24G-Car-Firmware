#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""联合台架诊断 YBS/YBA 解析回归。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from yaw_bench_monitor import CSV_FIELDS, parse_yaw_bench_line


def test_ybs():
    old = ("YBS,000186A0,17,1,3,1,230,230,230,230,230,"
           "-381,-12,0,0,-")
    rec = parse_yaw_bench_line(old)
    assert rec is not None
    assert rec["kind"] == "YBS"
    assert rec["tick"] == 0x186A0
    assert rec["seq"] == 17 and rec["mode"] == 1 and rec["phase"] == 3
    assert rec["stable"] == 1 and rec["setpoint"] == 230
    assert rec["pwm2"] == 230
    assert rec["gyro_z_raw"] == -381 and rec["gyro_z_q10"] == -12
    assert rec["yaw_target_q10"] == 0
    assert rec["temp_valid"] == 0 and rec["temp_raw"] is None
    assert "valid_n" not in rec

    means = old + ",120,-381,-12"
    rec = parse_yaw_bench_line(means)
    assert rec is not None
    assert rec["valid_n"] == 120
    assert rec["gyro_z_raw_mean"] == -381
    assert rec["gyro_z_q10_mean"] == -12
    assert "run_state" not in rec

    new = means + ",2,6,7,127,0"
    rec = parse_yaw_bench_line(new)
    assert rec is not None
    assert rec["run_state"] == 2 and rec["seq_step"] == 6
    assert rec["seq_total"] == 7
    assert rec["step_mask"] == 127 and rec["missing_mask"] == 0


def test_yba():
    old = ("YBA,000186A1,18,2,1,1,27533,11832,1,20,"
           "12,31,4800,5120,25,40,4900,5200,"
           "120,45,80,40,2,1")
    rec = parse_yaw_bench_line(old)
    assert rec is not None
    assert rec["kind"] == "YBA"
    assert rec["tick"] == 0x186A1 and rec["seq"] == 18
    assert rec["mode"] == 2 and rec["phase"] == 1
    assert rec["limited"] == 1 and rec["segment"] == 1
    assert rec["s_rp_q15"] == 27533 and rec["s_yaw_q15"] == 11832
    assert rec["win_n"] == 20
    assert rec["alloc_mean_us"] == 12 and rec["alloc_max_us"] == 31
    assert rec["tick_mean_us"] == 4800 and rec["tick_max_us"] == 5120
    assert rec["unsat_alloc_max_us"] == 25 and rec["sat_alloc_max_us"] == 40
    assert rec["unsat_tick_max_us"] == 4900 and rec["sat_tick_max_us"] == 5200
    assert rec["sat_ticks"] == 120 and rec["sat_max_run"] == 45
    assert rec["seg1_ticks"] == 80 and rec["seg2_ticks"] == 40
    assert rec["uart_drop"] == 2 and rec["missed_ticks"] == 1
    assert "base_pwm" not in rec

    pwm = old + ",190,230,231,232,233"
    rec = parse_yaw_bench_line(pwm)
    assert rec is not None
    assert rec["base_pwm"] == 190
    assert (rec["pwm0"], rec["pwm1"], rec["pwm2"], rec["pwm3"]) == (
        230, 231, 232, 233)
    assert "over5ms_ticks" not in rec

    new = pwm + ",3,1"
    rec = parse_yaw_bench_line(new)
    assert rec is not None
    assert rec["over5ms_ticks"] == 3
    assert rec["deadline_miss_ticks"] == 1


def test_reject_other_and_bad():
    assert parse_yaw_bench_line("B6,FFFFFFFF,1,1,2,3,4,0,5,1") is None
    assert parse_yaw_bench_line("YBS,1,2,3") is None
    assert parse_yaw_bench_line("YBA,1,2,3,4,5") is None
    assert parse_yaw_bench_line("") is None
    # CSV 必须保留两段实验共用的关键列。
    for key in ("kind", "tick", "seq", "mode", "phase", "pwm0",
                "gyro_z_raw", "s_rp_q15", "tick_max_us", "uart_drop",
                "base_pwm", "valid_n", "gyro_z_raw_mean",
                "run_state", "missing_mask", "over5ms_ticks",
                "deadline_miss_ticks"):
        assert key in CSV_FIELDS


def main():
    test_ybs()
    test_yba()
    test_reject_other_and_bad()
    print("PASS yaw bench parser: old/means/new YBS and old/PWM/new YBA")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
