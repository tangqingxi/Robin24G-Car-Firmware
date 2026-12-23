#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 FlightTuning.h 的垂向高度低通截止频率生成数字滤波系数头。

唯一调参入口是 C_VERTICAL_HEIGHT_FC_HZ，单位为 Hz。本脚本按 200 Hz
采样率的一阶低通 -3 dB 计算系数：
  w = 2*pi*fc/200
  alpha = 1 - (2 - cos(w) - sqrt((2-cos(w))^2 - 1))
结果按 1/65536 的整数计数写入 BaroVerticalAlpha.h；例如 5 Hz -> 9509。
IDE 构建通过 makefile.targets 在 FlightTuning.h 变化后自动重跑本脚本。
"""
import argparse
import math
from pathlib import Path
import re


def read_hz(text, name):
    match = re.search(r"#define\s+" + name + r"\s+\(([-0-9.]+)f\)", text)
    if not match:
        raise SystemExit("未找到 " + name)
    return float(match.group(1))


def alpha_q16(fc_hz, fs_hz=200.0):
    w = 2.0 * math.pi * fc_hz / fs_hz
    c = math.cos(w)
    b = 2.0 - c - math.sqrt((2.0 - c) ** 2 - 1.0)
    # 滤波系数按 1/65536 计数：alpha=1.0 对应 65536，
    # 5 Hz 截止频率对应约 0.145 -> 9509，逐拍只做整数乘加。
    return round((1.0 - b) * 65536.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flight-tuning", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    text = args.flight_tuning.read_text(encoding="utf-8")
    fh = read_hz(text, "C_VERTICAL_HEIGHT_FC_HZ")
    header = f"""#ifndef BARO_VERTICAL_ALPHA_H
#define BARO_VERTICAL_ALPHA_H

/* 自动生成：由 FlightTuning.h 的 垂向估计高度低通截止频率换算数字 -3 dB Q16。
 * 垂向高度 {fh:g} Hz -> {alpha_q16(fh)}。
 * 修改 FlightTuning.h 的 Hz 后重新生成；逐拍只使用这里的整数。 */
#define C_VERTICAL_HEIGHT_ALPHA_Q16 {alpha_q16(fh)}

#endif /* BARO_VERTICAL_ALPHA_H */
"""
    args.out.write_text(header, encoding="utf-8", newline="\n")
    print(f"vertical height alpha: {fh:g}Hz={alpha_q16(fh)}")


if __name__ == "__main__":
    main()
