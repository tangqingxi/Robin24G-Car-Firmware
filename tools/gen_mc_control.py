#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 FlightTuning.h 的物理单位参数生成姿态 P 与角速度 PID 增益头。

读取的物理参数及单位：
  - FLIGHT_MC_ATT_KP_ROLL/PITCH/YAW：姿态四元数误差到目标角速度，单位 1/s；
  - FLIGHT_MC_RATE_KP_ROLL/PITCH/YAW：角速度误差到力矩，单位 1/s；
  - FLIGHT_MC_RATE_KI_ROLL/PITCH/YAW：角速度误差积分到力矩，单位 1/s²；
  - FLIGHT_MC_RATE_KD_ROLL/PITCH/YAW：角速度误差微分到力矩，无量纲。
日常只改 FlightTuning.h 的物理小数；本工具在构建前换算成整数写入
McControlTuning.h，正式 TC32 逐拍路径只读整数，不执行浮点。
"""
import argparse
import math
import re
from pathlib import Path

ATT_GAINS = [
    ("FLIGHT_MC_ATT_KP_ROLL", "MC_ATT_KP_ROLL_Q16"),
    ("FLIGHT_MC_ATT_KP_PITCH", "MC_ATT_KP_PITCH_Q16"),
    ("FLIGHT_MC_ATT_KP_YAW", "MC_ATT_KP_YAW_Q16"),
]
RATE_GAINS = [
    ("FLIGHT_MC_RATE_KP_ROLL", "MC_RATE_KP_ROLL_Q16"),
    ("FLIGHT_MC_RATE_KP_PITCH", "MC_RATE_KP_PITCH_Q16"),
    ("FLIGHT_MC_RATE_KP_YAW", "MC_RATE_KP_YAW_Q16"),
    ("FLIGHT_MC_RATE_KI_ROLL", "MC_RATE_KI_ROLL_Q16"),
    ("FLIGHT_MC_RATE_KI_PITCH", "MC_RATE_KI_PITCH_Q16"),
    ("FLIGHT_MC_RATE_KI_YAW", "MC_RATE_KI_YAW_Q16"),
    ("FLIGHT_MC_RATE_KD_ROLL", "MC_RATE_KD_ROLL_Q16"),
    ("FLIGHT_MC_RATE_KD_PITCH", "MC_RATE_KD_PITCH_Q16"),
    ("FLIGHT_MC_RATE_KD_YAW", "MC_RATE_KD_YAW_Q16"),
]


def value(text, name):
    m = re.search(rf"^\s*#define\s+{re.escape(name)}\s+([^\s/]+)", text, re.M)
    if not m:
        raise SystemExit(f"找不到宏 {name}")
    raw = m.group(1)
    if raw.endswith(("f", "F")):
        raw = raw[:-1]
    try:
        return float(raw)
    except ValueError:
        raise SystemExit(f"宏 {name} 不是小数：{raw}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight-tuning", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    text = Path(args.flight_tuning).read_text(encoding="utf-8")

    rows = []
    for name, macro in ATT_GAINS + RATE_GAINS:
        v = value(text, name)
        if not math.isfinite(v):
            raise SystemExit(f"{name} 不是有限数值（NaN/Inf）：{v}")
        if v < 0.0:
            raise SystemExit(f"{name} 不能为负：{v}")
        # 统一按 1/65536 的整数计数：例如 6.0 1/s -> 393216，
        # 0.1 无量纲 -> 6554；运行时按同一比例换回 SI 物理值。
        q = int(round(v * 65536.0))
        if q > 0x7FFFFFFF:
            raise SystemExit(f"{name} 的 Q16 值 {q} 超出 s32 正数范围")
        rows.append((name, macro, v, q))

    def block(items):
        return "".join(
            f"#ifndef {macro}\n#define {macro:<31} {q}\n#endif\n"
            for _, macro, _, q in items)

    att = rows[:len(ATT_GAINS)]
    rate = rows[len(ATT_GAINS):]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(f"""/*
 * McControlTuning.h
 *
 * 由 tools/gen_mc_control.py 从 FlightTuning.h 自动生成。
 * 正式逐拍路径只读整数，不执行浮点。
 *
 * 整数与物理值换算：增益整数除以 65536 得到物理值。
 * 例如当前姿态滚转 P {att[0][3]}/65536 = {att[0][2]:g} s⁻¹；
 * D 整数 6554/65536 ≈ 0.1（无量纲）。
 *
 * 姿态 P 单位 s⁻¹：
 *   滚转 / 俯仰 / 偏航 = {att[0][2]:g} / {att[1][2]:g} / {att[2][2]:g}
 * 角速度 P 单位 s⁻¹：
 *   滚转 / 俯仰 / 偏航 = {rate[0][2]:g} / {rate[1][2]:g} / {rate[2][2]:g}
 * 角速度 I 单位 s⁻²：
 *   滚转 / 俯仰 / 偏航 = {rate[3][2]:g} / {rate[4][2]:g} / {rate[5][2]:g}
 * 角速度 D 无量纲：
 *   滚转 / 俯仰 / 偏航 = {rate[6][2]:g} / {rate[7][2]:g} / {rate[8][2]:g}
 */
#ifndef MC_CONTROL_TUNING_H
#define MC_CONTROL_TUNING_H

/* 姿态 P，单位 s⁻¹。 */
{block(att)}
/* 角速度 P，单位 s⁻¹。 */
{block(rate[:3])}
/* 角速度 I，单位 s⁻²。 */
{block(rate[3:6])}
/* 角速度 D，无量纲。 */
{block(rate[6:])}
#endif /* MC_CONTROL_TUNING_H */
""", encoding="utf-8")
    print(f"generated {out}: " + ", ".join(
        f"{macro}={q}" for _, macro, _, q in rows))


if __name__ == "__main__":
    main()
