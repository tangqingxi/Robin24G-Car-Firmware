#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证只改 FlightTuning.h 的最大倾角时，两种模式的量程同步变化。

生成头中的编码：倾角按 0.01° 计数（30° -> 3000），偏航角速度按
1/1024 rad/s（3 rad/s -> 3072），垂速按 1/65536 m/s（0.5 m/s -> 32768），
Altitude 水平加速度按 1/1024 m/s²（9.80665·tan30° ≈ 5.66 -> 5798）。
本用例只改一个倾角源参数，检查 Stabilized 倾转和 Altitude 水平加速度
两处派生量同步变化。
"""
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


# 从生成头读取单个整数宏。
def parse(path, name):
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(rf"^\s*#define\s+{name}\s+(\d+)", text, re.M)
    if not m:
        raise SystemExit(f"生成头缺少 {name}")
    return int(m.group(1))


# 用给定的 FlightTuning.h 文本在临时目录生成头，并读出五项编码值。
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
        }


def main():
    text = TUNING.read_text(encoding="utf-8")
    # 先检验实际配置能生成，再用固定输入验证换算，避免调参改变参考值。
    run_generator(text)
    reference = {
        "FLIGHT_MAX_TILT_DEG": "30.0f",
        "FLIGHT_YAW_RATE_MAX_RAD_S": "3.0f",
        "FLIGHT_ALT_VZ_UP_MPS": "0.5f",
        "FLIGHT_ALT_VZ_DOWN_MPS": "0.25f",
    }
    for key, value in reference.items():
        text, count = re.subn(rf"(#define\s+{key}\s+)[^\s/]+", rf"\g<1>{value}", text)
        if count != 1:
            raise SystemExit(f"参数缺失或重复 {key}")
    base = run_generator(text)
    # 参考 30° 倾角、3 rad/s 偏航、0.5/0.25 m/s 升降垂速。
    if base["tilt"] != 3000 or base["yaw"] != 3072 or \
            base["vz_up"] != 32768 or base["vz_down"] != 16384 or \
            base["acc"] != 5798:
        raise SystemExit(f"默认参数换算错误：{base}")

    # 只把唯一倾角源参数从 30° 改为 45°，验证姿态倾转上限和
    # Altitude 水平加速度上限同步变化。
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
