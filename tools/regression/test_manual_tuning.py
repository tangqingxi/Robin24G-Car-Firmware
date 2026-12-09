#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证只改 FlightTuning.h 的最大倾角时，两种模式定点量程同步变化。"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
TUNING = (ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" /
          "Robin_24G_Car" / "flight" / "FlightTuning.h")
MODEL = TUNING.parent / "model.h"
GEN = ROOT / "tools" / "gen_manual_setpoint.py"


def parse(path, name):
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(rf"^\s*#define\s+{name}\s+(\d+)", text, re.M)
    if not m:
        raise SystemExit(f"生成头缺少 {name}")
    return int(m.group(1))


def run_generator(tuning_text):
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "FlightTuning.h"
        out = Path(td) / "ManualSetpointTuning.h"
        src.write_text(tuning_text, encoding="utf-8")
        r = subprocess.run([sys.executable, str(GEN),
                            "--flight-tuning", str(src),
                            "--model", str(MODEL), "--out", str(out)],
                           capture_output=True, text=True, errors="replace")
        if r.returncode != 0:
            raise SystemExit(f"生成器失败：{r.stdout}{r.stderr}")
        return {
            "tilt": parse(out, "MS_TILT_DEG100"),
            "acc": parse(out, "MS_ALT_ACC_Q10"),
            "yaw": parse(out, "MS_YAW_RATE_Q10"),
            "vz_up": parse(out, "MS_ALT_VZ_UP_Q16"),
            "vz_down": parse(out, "MS_ALT_VZ_DOWN_Q16"),
            "lock": parse(out, "MS_ALT_LOCK_VZ_Q16"),
        }


def main():
    text = TUNING.read_text(encoding="utf-8")
    base = run_generator(text)
    if base["tilt"] != 3000 or base["yaw"] != 3072 or \
            base["vz_up"] != 32768 or base["vz_down"] != 16384 or \
            base["lock"] != 3277 or base["acc"] != 5798:
        raise SystemExit(f"默认参数换算错误：{base}")

    # 只替换 FlightTuning.h 的唯一倾角，验证姿态和加速度量程同步变化。
    changed, n = re.subn(
        r"(#define\s+FLIGHT_MAX_TILT_DEG\s+)30\.0f",
        r"\g<1>45.0f", text, count=1)
    if n != 1:
        raise SystemExit("无法替换 FLIGHT_MAX_TILT_DEG")
    maxed = run_generator(changed)
    if maxed["tilt"] != 4500 or maxed["acc"] != 10042:
        raise SystemExit(f"45° 派生不同步：{maxed}")

    print("PASS manual tuning: 30° -> 3000/5798, 45° -> 4500/10042")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
