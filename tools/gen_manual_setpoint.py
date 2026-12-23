#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 FlightTuning.h 的物理单位参数生成 ManualSetpoint 定点常量头。

日常只改 FlightTuning.h 中的度、rad/s、m/s 小数；本工具在构建前读取：
  - FLIGHT_MAX_TILT_DEG：最大倾角，单位度；
  - FLIGHT_YAW_RATE_MAX_RAD_S：满杆偏航角速度，单位 rad/s；
  - FLIGHT_ALT_VZ_UP_MPS / FLIGHT_ALT_VZ_DOWN_MPS：定高上升/下降垂速，单位 m/s；
  - model.h 的 MODEL_GRAVITY_Q16：重力加速度，除以 65536 得 m/s²。
再派生 Altitude 水平加速度上限 a = g·tan(最大倾角)，单位为 m/s²。

整数编码只在下面各转换语句旁说明一次。生成头文件只包含整数宏，
正式 TC32 逐拍路径不执行浮点。
"""
import math
import re
from pathlib import Path
import argparse


def define_value(text, name):
    m = re.search(rf"^\s*#define\s+{re.escape(name)}\s+([^\s/]+)", text, re.M)
    if not m:
        raise SystemExit(f"找不到宏 {name}")
    value = m.group(1)
    if value.endswith("f") or value.endswith("F"):
        value = value[:-1]
    try:
        return float(value)
    except ValueError:
        raise SystemExit(f"宏 {name} 不是小数：{value}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight-tuning", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    tuning = Path(args.flight_tuning).read_text(encoding="utf-8")
    model = Path(args.model).read_text(encoding="utf-8")

    tilt_deg = define_value(tuning, "FLIGHT_MAX_TILT_DEG")
    yaw_rate = define_value(tuning, "FLIGHT_YAW_RATE_MAX_RAD_S")
    vz_up = define_value(tuning, "FLIGHT_ALT_VZ_UP_MPS")
    vz_down = define_value(tuning, "FLIGHT_ALT_VZ_DOWN_MPS")
    gravity_q16 = define_value(model, "MODEL_GRAVITY_Q16")
    gravity = gravity_q16 / 65536.0

    if not (0.0 < tilt_deg <= 45.0):
        raise SystemExit("FLIGHT_MAX_TILT_DEG 必须在 (0, 45] 度")
    if not (0.0 < yaw_rate):
        raise SystemExit("FLIGHT_YAW_RATE_MAX_RAD_S 必须为正")
    if not (0.0 < vz_up <= 10.0 and 0.0 < vz_down <= 10.0):
        raise SystemExit("定高升降速度必须在 (0, 10] m/s")

    # 倾角按 0.01° 计数：30.0° -> 3000，用于限幅姿态倾转。
    tilt_deg100 = int(round(tilt_deg * 100.0))
    # 偏航角速度按 1/1024 rad/s 计数：1.5 rad/s -> 1536，用作前馈。
    yaw_q10 = int(round(yaw_rate * 1024.0))
    # 垂速按 1/65536 m/s 计数：0.5 m/s -> 32768，正负方向由调用方决定。
    vz_up_q16 = int(round(vz_up * 65536.0))
    vz_down_q16 = int(round(vz_down * 65536.0))
    # 水平加速度上限按 1/1024 m/s² 计数：9.80665·tan30° ≈ 5.66 m/s² -> 5798。
    alt_acc_q10 = int(round(gravity * math.tan(math.radians(tilt_deg)) * 1024.0))

    text = f"""/*
 * ManualSetpointTuning.h
 *
 * 由 tools/gen_manual_setpoint.py 从 FlightTuning.h 和 model.h 自动生成，
 * 不要手工修改。所有值均为整数定点，正式 TC32 逐拍路径只读这些常量。
 *
 * 源参数：
 *   最大倾角 {tilt_deg:g} 度
 *   满杆偏航角速度 {yaw_rate:g} rad/s
 *   上升/下降垂速 {vz_up:g}/{vz_down:g} m/s
 *   重力 {gravity:g} m/s²
 */
#ifndef MANUAL_SETPOINT_TUNING_H
#define MANUAL_SETPOINT_TUNING_H

/* 允许主机回归用 -D 覆盖以验证边界；正式构建由生成器写入。 */
#ifndef MS_TILT_DEG100
#define MS_TILT_DEG100                  {tilt_deg100}
#endif
#ifndef MS_YAW_RATE_Q10
#define MS_YAW_RATE_Q10                 {yaw_q10}
#endif
#ifndef MS_ALT_VZ_UP_Q16
#define MS_ALT_VZ_UP_Q16                {vz_up_q16}
#endif
#ifndef MS_ALT_VZ_DOWN_Q16
#define MS_ALT_VZ_DOWN_Q16              {vz_down_q16}
#endif
#ifndef MS_ALT_ACC_Q10
#define MS_ALT_ACC_Q10                  {alt_acc_q10}
#endif

/* 生成后的整数范围检查；这里不使用浮点宏做 #if 比较。 */
#if MS_TILT_DEG100 <= 0 || MS_TILT_DEG100 > 4500
#error "MS_TILT_DEG100 必须在 (0, 4500]"
#endif
#if MS_ALT_VZ_UP_Q16 <= 0 || MS_ALT_VZ_DOWN_Q16 <= 0
#error "定高升降速度必须为正"
#endif
#if MS_ALT_ACC_Q10 <= 0
#error "Altitude 水平加速度上限必须为正"
#endif

#endif /* MANUAL_SETPOINT_TUNING_H */
"""
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")
    print(f"generated {out}: tilt={tilt_deg100}, yaw_q10={yaw_q10}, "
          f"vz={vz_up_q16}/{vz_down_q16}, "
          f"alt_acc_q10={alt_acc_q10}")


if __name__ == "__main__":
    main()
