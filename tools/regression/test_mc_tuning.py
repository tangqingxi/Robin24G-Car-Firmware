#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证姿态 P 与角速度 PID 的物理增益由 FlightTuning.h 正确换算。

生成器统一按 1/65536 的整数计数写入生成头：例如姿态 P 6.0 1/s
对应 393216，角速度 D 0.1 对应 6554。测试读取这些整数并与期望的
物理增益比较，不修改运行逻辑。
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
TUNING = (ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" /
          "Robin_24G_Car" / "flight" / "FlightTuning.h")
GEN = ROOT / "tools" / "gen_mc_control.py"
NAMES = ["MC_ATT_KP_ROLL_Q16", "MC_ATT_KP_PITCH_Q16", "MC_ATT_KP_YAW_Q16"]
NAMES += [f"MC_RATE_{kind}_{axis}_Q16"
          for kind in ("KP", "KI", "KD")
          for axis in ("ROLL", "PITCH", "YAW")]


# 从生成头读取增益宏；数值是 1/65536 的物理增益计数。
def parse(path):
    text = Path(path).read_text(encoding="utf-8")
    out = {}
    for name in NAMES:
        m = re.search(rf"^\s*#define\s+{name}\s+(-?\d+)", text, re.M)
        if not m:
            raise SystemExit(f"缺少 {name}")
        out[name] = int(m.group(1))
    return out


# 在临时目录调用生成器，读取生成头；临时文件不会写入仓库。
def generate(text):
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "FlightTuning.h"
        out = Path(td) / "McControlTuning.h"
        src.write_text(text, encoding="utf-8")
        r = subprocess.run([sys.executable, str(GEN),
                            "--flight-tuning", str(src), "--out", str(out)],
                           capture_output=True, text=True, errors="replace")
        if r.returncode != 0:
            raise SystemExit(f"生成器失败：{r.stdout}{r.stderr}")
        return parse(out)


# 非法输入必须让生成器非零退出、错误信息带宏名，且不留下半成品头。
def expect_reject(text, needle):
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "FlightTuning.h"
        out = Path(td) / "McControlTuning.h"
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
        "FLIGHT_MC_ATT_KP_ROLL": "5.859375f",
        "FLIGHT_MC_ATT_KP_PITCH": "5.859375f",
        "FLIGHT_MC_ATT_KP_YAW": "2.0f",
        "FLIGHT_MC_RATE_KP_ROLL": "30.0f",
        "FLIGHT_MC_RATE_KP_PITCH": "18.0f",
        "FLIGHT_MC_RATE_KP_YAW": "19.0f",
        "FLIGHT_MC_RATE_KI_ROLL": "0.0f",
        "FLIGHT_MC_RATE_KI_PITCH": "0.0f",
        "FLIGHT_MC_RATE_KI_YAW": "0.0f",
        "FLIGHT_MC_RATE_KD_ROLL": "0.0f",
        "FLIGHT_MC_RATE_KD_PITCH": "0.0f",
        "FLIGHT_MC_RATE_KD_YAW": "0.0f",
    }
    for key, value in reference.items():
        text, count = re.subn(rf"(#define\s+{key}\s+)[^\s/]+", rf"\g<1>{value}", text)
        if count != 1:
            raise SystemExit(f"参数缺失或重复 {key}")
    got = generate(text)
    # 参考物理增益：姿态 P 5.859/5.859/2.0 1/s，
    # 角速度 P 30/18/19 1/s；整数按 1/65536 计数。
    expect = {
        "MC_ATT_KP_ROLL_Q16": 384000,
        "MC_ATT_KP_PITCH_Q16": 384000,
        "MC_ATT_KP_YAW_Q16": 131072,
        "MC_RATE_KP_ROLL_Q16": 1966080,
        "MC_RATE_KP_PITCH_Q16": 1179648,
        "MC_RATE_KP_YAW_Q16": 1245184,
    }
    for name in NAMES:
        want = expect.get(name, 0)
        if got[name] != want:
            raise SystemExit(f"{name}={got[name]}，期望 {want}")

    # 把滚转积分改为 1.0 1/s²、微分改为 0.1，验证非零 I/D 的换算。
    changed, n = re.subn(r"(#define\s+FLIGHT_MC_RATE_KI_ROLL\s+)0\.0f",
                         r"\g<1>1.0f", text, count=1)
    if n != 1:
        raise SystemExit("无法替换 I 增益")
    changed, n = re.subn(r"(#define\s+FLIGHT_MC_RATE_KD_ROLL\s+)0\.0f",
                         r"\g<1>0.1f", changed, count=1)
    if n != 1:
        raise SystemExit("无法替换 D 增益")
    nonzero = generate(changed)
    if nonzero["MC_RATE_KI_ROLL_Q16"] != 65536:
        raise SystemExit("I 增益换算错误")
    if nonzero["MC_RATE_KD_ROLL_Q16"] != 6554:
        raise SystemExit("D 增益换算错误")

    # 32768.0 1/s 放大后超出 s32 正数范围；nan/inf/负增益也必须拒绝。
    for name, val, needle in (
            ("FLIGHT_MC_ATT_KP_ROLL", "32768.0f", "FLIGHT_MC_ATT_KP_ROLL"),
            ("FLIGHT_MC_RATE_KP_PITCH", "nan", "FLIGHT_MC_RATE_KP_PITCH"),
            ("FLIGHT_MC_RATE_KI_YAW", "inf", "FLIGHT_MC_RATE_KI_YAW"),
            ("FLIGHT_MC_RATE_KD_YAW", "-0.1f", "FLIGHT_MC_RATE_KD_YAW")):
        bad, n = re.subn(rf"(#define\s+{name}\s+)[^\s/]+",
                         rf"\g<1>{val}", text, count=1)
        if n != 1:
            raise SystemExit(f"无法替换 {name}")
        expect_reject(bad, needle)

    print("PASS mc tuning: att 384000/384000/131072, "
          "rate P 1966080/1179648/1245184, I/D 0, "
          "I/D 1.0/0.1 -> 65536/6554, reject NaN/Inf/negative/overflow")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
