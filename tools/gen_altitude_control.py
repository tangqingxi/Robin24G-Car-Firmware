#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 FlightTuning.h 的物理单位参数生成 Altitude 垂向 P–PID 增益头。

读取的物理参数及单位：
  - FLIGHT_ALT_POS_P：高度误差到目标垂速的比例增益，单位 1/s；
  - FLIGHT_ALT_VZ_P：垂速误差到垂向加速度的比例增益，单位 1/s；
  - FLIGHT_ALT_VZ_I：垂速误差积分到垂向加速度，单位 1/s²；
  - FLIGHT_ALT_VZ_D：垂速误差微分到垂向加速度，无量纲。
日常只改 FlightTuning.h 中的物理小数；本工具在构建前换算成整数写入
AltitudeMcPosControlTuning.h，正式 TC32 逐拍路径只读整数，不执行浮点。
"""
import argparse
import math
import re
from pathlib import Path


def value(text, name):
    m = re.search(rf"^\s*#define\s+{re.escape(name)}\s+([^\s/]+)", text, re.M)
    if not m:
        raise SystemExit(f"找不到宏 {name}")
    v = m.group(1)
    if v.endswith(("f", "F")):
        v = v[:-1]
    try:
        return float(v)
    except ValueError:
        raise SystemExit(f"宏 {name} 不是小数：{v}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight-tuning", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    text = Path(args.flight_tuning).read_text(encoding="utf-8")
    gains = [
        ("FLIGHT_ALT_POS_P", value(text, "FLIGHT_ALT_POS_P")),
        ("FLIGHT_ALT_VZ_P", value(text, "FLIGHT_ALT_VZ_P")),
        ("FLIGHT_ALT_VZ_I", value(text, "FLIGHT_ALT_VZ_I")),
        ("FLIGHT_ALT_VZ_D", value(text, "FLIGHT_ALT_VZ_D")),
    ]
    # 全部参数先检查，再统一写生成头；避免留下半成品。
    q16 = []
    for name, v in gains:
        if not math.isfinite(v):
            raise SystemExit(f"{name} 不是有限数值（NaN/Inf）：{v}")
        if v < 0.0:
            raise SystemExit(f"{name} 不能为负：{v}")
        # 统一按 1/65536 的整数计数：例如 0.15 1/s -> 9830，
        # 1.0 1/s² -> 65536；运行时按同一比例换回 SI 物理值。
        q = int(round(v * 65536.0))
        if q > 0x7FFFFFFF:
            raise SystemExit(f"{name} 的 Q16 值 {q} 超出 s32 正数范围")
        q16.append(q)
    kz, kvp, kvi, kvd = (g[1] for g in gains)
    kz_q16, kvp_q16, kvi_q16, kvd_q16 = q16
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(f"""/*
 * AltitudeMcPosControlTuning.h
 *
 * 由 tools/gen_altitude_control.py 从 FlightTuning.h 自动生成。
 * 所有增益为 Q16；正式逐拍路径只读整数，不执行浮点。
 *
 * 高度 P {kz:g} 1/s，垂速 P {kvp:g} 1/s，
 * 垂速 I {kvi:g} 1/s²，垂速 D {kvd:g}（无量纲）。
 */
#ifndef ALTITUDE_MC_POS_CONTROL_TUNING_H
#define ALTITUDE_MC_POS_CONTROL_TUNING_H

/* 允许主机回归用 -D 覆盖；正式构建由生成器写入。 */
#ifndef ALT_KZ_Q16
#define ALT_KZ_Q16                      {kz_q16}
#endif
#ifndef ALT_KVP_Q16
#define ALT_KVP_Q16                     {kvp_q16}
#endif
#ifndef ALT_KVI_Q16
#define ALT_KVI_Q16                     {kvi_q16}
#endif
#ifndef ALT_KVD_Q16
#define ALT_KVD_Q16                     {kvd_q16}
#endif

#if ALT_KZ_Q16 < 0 || ALT_KVP_Q16 < 0 || ALT_KVI_Q16 < 0 || ALT_KVD_Q16 < 0
#error "Altitude P–PID Q16 增益不能为负"
#endif

#endif /* ALTITUDE_MC_POS_CONTROL_TUNING_H */
""", encoding="utf-8")
    print(f"generated {out}: kz={kz_q16}, kvp={kvp_q16}, "
          f"kvi={kvi_q16}, kvd={kvd_q16}")


if __name__ == "__main__":
    main()
