#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证 Altitude P–PID 物理参数正确换算为 Q16，且 I/D 非零配置可生成。"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
TUNING = (ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" /
          "Robin_24G_Car" / "flight" / "FlightTuning.h")
GEN = ROOT / "tools" / "gen_altitude_control.py"


def parse(path, name):
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(rf"^\s*#define\s+{name}\s+(-?\d+)", text, re.M)
    if not m:
        raise SystemExit(f"缺少 {name}")
    return int(m.group(1))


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


def main():
    text = TUNING.read_text(encoding="utf-8")
    base = generate(text)
    if base != {"ALT_KZ_Q16": 9830, "ALT_KVP_Q16": 196608,
                "ALT_KVI_Q16": 0, "ALT_KVD_Q16": 0}:
        raise SystemExit(f"默认 P–PID 换算错误：{base}")

    changed, n1 = re.subn(r"(#define\s+FLIGHT_ALT_VZ_I\s+)0\.0f",
                          r"\g<1>0.2f", text, count=1)
    changed, n2 = re.subn(r"(#define\s+FLIGHT_ALT_VZ_D\s+)0\.0f",
                          r"\g<1>0.1f", changed, count=1)
    if n1 != 1 or n2 != 1:
        raise SystemExit("无法替换 I/D 初值")
    got = generate(changed)
    if got["ALT_KVI_Q16"] != 13107 or got["ALT_KVD_Q16"] != 6554:
        raise SystemExit(f"非零 I/D 换算错误：{got}")
    print("PASS altitude tuning: default 9830/196608/0/0, "
          "I/D 0.2/0.1 -> 13107/6554")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
