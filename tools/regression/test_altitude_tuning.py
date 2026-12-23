#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证 Altitude 垂向 P–PID 物理参数正确换算，且 I/D 非零配置可生成。

生成器统一按 1/65536 的整数计数：例如比例增益 0.15 1/s 对应 9830，
垂速 P 3.0 1/s 对应 196608，I 0.2 1/s² 对应 13107。
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
TUNING = (ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" /
          "Robin_24G_Car" / "flight" / "FlightTuning.h")
GEN = ROOT / "tools" / "gen_altitude_control.py"


# 从生成头读取单个增益宏，返回其整数计数。
def parse(path, name):
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(rf"^\s*#define\s+{name}\s+(-?\d+)", text, re.M)
    if not m:
        raise SystemExit(f"缺少 {name}")
    return int(m.group(1))


# 在临时目录调用生成器并读出四项增益；不写入仓库。
def generate(text):
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "FlightTuning.h"
        out = Path(td) / "AltitudeMcPosControlTuning.h"
        src.write_text(text, encoding="utf-8")
        r = subprocess.run([sys.executable, str(GEN),
                            "--flight-tuning", str(src), "--out", str(out)],
                           capture_output=True, text=True, errors="replace")
        if r.returncode != 0:
            raise SystemExit(f"生成器失败：{r.stdout}{r.stderr}")
        return {k: parse(out, k) for k in
                ("ALT_KZ_Q16", "ALT_KVP_Q16", "ALT_KVI_Q16", "ALT_KVD_Q16")}


# 非法输入必须让生成器非零退出、错误信息带宏名，且不留下半成品头。
def expect_reject(text, needle):
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "FlightTuning.h"
        out = Path(td) / "AltitudeMcPosControlTuning.h"
        src.write_text(text, encoding="utf-8")
        r = subprocess.run([sys.executable, str(GEN),
                            "--flight-tuning", str(src), "--out", str(out)],
                           capture_output=True, text=True, errors="replace")
        if r.returncode == 0:
            raise SystemExit(f"生成器未拒绝：{needle}")
        if needle not in r.stdout + r.stderr:
            raise SystemExit(f"错误信息缺少 {needle}：{r.stdout}{r.stderr}")
        if out.exists():
            raise SystemExit("检查失败后仍写出了生成头")


def main():
    text = TUNING.read_text(encoding="utf-8")
    # 先检验实际配置能生成，再用固定输入验证换算，避免调参改变参考值。
    generate(text)
    reference = {
        "FLIGHT_ALT_POS_P": "0.15f",
        "FLIGHT_ALT_VZ_P": "3.0f",
        "FLIGHT_ALT_VZ_I": "0.0f",
        "FLIGHT_ALT_VZ_D": "0.0f",
    }
    for key, value in reference.items():
        text, count = re.subn(rf"(#define\s+{key}\s+)[^\s/]+", rf"\g<1>{value}", text)
        if count != 1:
            raise SystemExit(f"参数缺失或重复 {key}")
    base = generate(text)
    # 参考物理增益：高度 P 0.15 1/s、垂速 P 3.0 1/s，I/D 为 0。
    if base != {"ALT_KZ_Q16": 9830, "ALT_KVP_Q16": 196608,
                "ALT_KVI_Q16": 0, "ALT_KVD_Q16": 0}:
        raise SystemExit(f"默认 P–PID 换算错误：{base}")

    # 把 I 改为 0.2 1/s²、D 改为 0.1，验证非零值换算。
    changed, n1 = re.subn(r"(#define\s+FLIGHT_ALT_VZ_I\s+)0\.0f",
                          r"\g<1>0.2f", text, count=1)
    changed, n2 = re.subn(r"(#define\s+FLIGHT_ALT_VZ_D\s+)0\.0f",
                          r"\g<1>0.1f", changed, count=1)
    if n1 != 1 or n2 != 1:
        raise SystemExit("无法替换 I/D 初值")
    got = generate(changed)
    if got["ALT_KVI_Q16"] != 13107 or got["ALT_KVD_Q16"] != 6554:
        raise SystemExit(f"非零 I/D 换算错误：{got}")

    # 32768.0 1/s 放大后超出 s32 正数范围；nan/inf/负增益也必须拒绝，
    # 且不写出半成品头文件。
    for name, val, needle in (
            ("FLIGHT_ALT_POS_P", "32768.0f", "FLIGHT_ALT_POS_P"),
            ("FLIGHT_ALT_VZ_P", "nan", "FLIGHT_ALT_VZ_P"),
            ("FLIGHT_ALT_VZ_I", "inf", "FLIGHT_ALT_VZ_I"),
            ("FLIGHT_ALT_VZ_D", "-0.1f", "FLIGHT_ALT_VZ_D")):
        bad, n = re.subn(rf"(#define\s+{name}\s+)[^\s/]+",
                         rf"\g<1>{val}", text, count=1)
        if n != 1:
            raise SystemExit(f"无法替换 {name}")
        expect_reject(bad, needle)

    # 32767.0 1/s 仍在 s32 合法范围内，必须能生成且不舍入溢出。
    edge, n = re.subn(r"(#define\s+FLIGHT_ALT_POS_P\s+)0\.15f",
                      r"\g<1>32767.0f", text, count=1)
    if n != 1:
        raise SystemExit("无法替换边界值")
    boundary = generate(edge)
    if boundary["ALT_KZ_Q16"] != 2147418112:
        raise SystemExit(f"s32 合法边界换算错误：{boundary}")

    print("PASS altitude tuning: default 9830/196608/0/0, "
          "I/D 0.2/0.1 -> 13107/6554, reject NaN/Inf/negative/overflow, "
          "s32 edge ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
