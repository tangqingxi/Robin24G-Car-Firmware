#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 FlightTuning.h 生成 Altitude 垂向 P–PID 的 Q16 定点增益。

日常只改 FlightTuning.h 中的物理单位小数；生成器负责四舍五入为 Q16。
正式 TC32 逐拍路径只读整数，不执行浮点。
"""
import argparse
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
    kz = value(text, "FLIGHT_ALT_POS_P")
    kvp = value(text, "FLIGHT_ALT_VZ_P")
    kvi = value(text, "FLIGHT_ALT_VZ_I")
    kvd = value(text, "FLIGHT_ALT_VZ_D")
    if min(kz, kvp, kvi, kvd) < 0.0:
        raise SystemExit("Altitude P–PID 增益不能为负")
    kz_q16 = int(round(kz * 65536.0))
    kvp_q16 = int(round(kvp * 65536.0))
    kvi_q16 = int(round(kvi * 65536.0))
    kvd_q16 = int(round(kvd * 65536.0))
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
