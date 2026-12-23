#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""姿态 Kp 对比 ATTK 二进制帧解析回归。

帧内单位与编码：加速度 mg（1000 = 1g），角速度 1/1024 rad/s，
四元数 1.0 = 32768，Kp 1/s 按 1/65536 编码（65536 = 1.0 1/s），
时间字段 µs、tick 为系统时钟计数。覆盖 v1/v2/v3 帧、长间隔、
PWM/解锁字段和坏帧拒绝。
"""
import math
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from att_kp_monitor import (ATTK_HDR_V1, ATTK_HDR_V2, ATTK_HDR_V3,
                            ATTK_LEN_V2, ATTK_LEN_V3, ATTK_MAGIC_V1,
                            ATTK_MAGIC_V2, ATTK_MAGIC_V3, CSV_FIELDS,
                            parse_attk)


# 默认帧模拟 Kp=2.0/6.0/10.0，即整数 65536/196608/327680。
def make_frame(tick=0x12345678, dt_us=5000, valid=0x0F,
               acc=(0, 1000, 0), gyro=(0, 0, 0),
               qs=((32768, 0, 0, 0), (32768, 0, 0, 0),
                   (32768, 0, 0, 0)),
               kp=(65536, 196608, 327680), skip=2, drop=1,
               tmax=1200, seq=7, long_gaps=0):
    return struct.pack(
        ATTK_HDR_V2, ATTK_MAGIC_V2, tick, dt_us, valid,
        acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2],
        *qs[0], *qs[1], *qs[2], *kp, skip, drop, tmax, seq,
        long_gaps)


def make_v3_frame(pwm=(60, 60, 60, 60), armed=1):
    return struct.pack(
        ATTK_HDR_V3, ATTK_MAGIC_V3, 0x12345678, 5000, 0x0F,
        0, 1000, 0, 0, 0, 0,
        32768, 0, 0, 0, 32768, 0, 0, 0, 32768, 0, 0, 0,
        65536, 196608, 327680, 0, 0, 1200, 9, 0,
        pwm[0], pwm[1], pwm[2], pwm[3], armed)


def make_v1_frame():
    return struct.pack(
        ATTK_HDR_V1, ATTK_MAGIC_V1, 0x1111, 5000, 0x0F,
        0, 1000, 0, 0, 0, 0,
        32768, 0, 0, 0, 32768, 0, 0, 0, 32768, 0, 0, 0,
        16384, 32768, 65536, 1, 0, 1000, 3)


def test_parse():
    frame = make_frame()
    assert len(frame) == ATTK_LEN_V2
    rec = parse_attk(frame)
    assert rec is not None
    assert rec["frame_version"] == 2
    assert rec["tick"] == 0x12345678
    assert rec["dt_us"] == 5000 and rec["valid_mask"] == 0x0F
    assert rec["long_gaps"] == 0
    assert rec["sample_valid"] == 1
    assert (rec["group0_valid"], rec["group1_valid"],
            rec["group2_valid"]) == (1, 1, 1)
    assert (rec["acc_x_mg"], rec["acc_y_mg"], rec["acc_z_mg"]) == (0, 1000, 0)
    assert rec["acc_g"] == "1.0000"
    assert (rec["kp0_q15"], rec["kp1_q15"], rec["kp2_q15"]) == (
        65536, 196608, 327680)
    assert rec["skip"] == 2 and rec["uart_drop"] == 1
    assert rec["tick_max_us"] == 1200 and rec["seq"] == 7

    # 120 ms 断采：dt_us 必须完整保存（不能截断成 16 位），
    # 并带累计长间隔次数。
    rec = parse_attk(make_frame(dt_us=120000, long_gaps=1))
    assert rec is not None
    assert rec["dt_us"] == 120000 and rec["long_gaps"] == 1

    # 带桨 v3：四路实际 PWM 和解锁状态。
    rec = parse_attk(make_v3_frame())
    assert rec is not None
    assert rec["frame_version"] == 3 and rec["armed"] == 1
    assert (rec["pwm0"], rec["pwm1"], rec["pwm2"], rec["pwm3"]) == (
        60, 60, 60, 60)
    assert len(make_v3_frame()) == ATTK_LEN_V3

    # 旧版 v1 帧仍可解析：dt 为 16 位，长间隔字段补 0，
    # 保证旧日志工具兼容。
    rec = parse_attk(make_v1_frame())
    assert rec is not None
    assert rec["frame_version"] == 1 and rec["dt_us"] == 5000
    assert rec["long_gaps"] == 0
    assert abs(float(rec["roll_0_deg"])) < 1e-6
    assert abs(float(rec["pitch_0_deg"])) < 1e-6

    # 30° roll 四元数：q=(cos15°, sin15°,0,0)，解析应回到 30°。
    q30 = (int(round(math.cos(math.radians(15)) * 32768)),
           int(round(math.sin(math.radians(15)) * 32768)), 0, 0)
    rec = parse_attk(make_frame(qs=(q30, q30, q30)))
    assert rec is not None
    assert abs(float(rec["roll_0_deg"]) - 30.0) < 0.01


# 空帧、短帧、错魔数和截断帧都必须返回 None，不能读出越界数据。
def test_reject():
    assert parse_attk(b"") is None
    assert parse_attk(b"ATK\x01" + b"\0" * 10) is None
    bad = bytearray(make_frame())
    bad[0] = ord("X")
    assert parse_attk(bytes(bad)) is None
    assert parse_attk(make_v1_frame()[:-1]) is None
    # CSV 必须包含同拍输入、三组结果和单位。
    for key in ("acc_x_mg", "gyro_x_q10", "q0_w", "q1_w", "q2_w",
                "roll_0_deg", "pitch_2_deg", "kp0_q15", "kp2_q15",
                "valid_mask", "skip", "tick_max_us", "long_gaps",
                "frame_version", "armed", "pwm0", "pwm3"):
        assert key in CSV_FIELDS


def main():
    test_parse()
    test_reject()
    print("PASS attitude Kp parser: v1/v2/v3, 120ms dt, long_gaps, pwm, reject bad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
