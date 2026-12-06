#!/usr/bin/env python3
"""把拆分后的飞控模块加入 TC32 生成的 subdir.mk（构建目录被 .gitignore 忽略）。

用法：
  python tools/patch_flight_build.py <Robin_24G_Car_Flash>/vendor/Robin_24G_Car/subdir.mk
可重复运行；已存在的源文件、目标文件和规则不会重复插入。
"""
from pathlib import Path
import sys

MODULES = [
    # 应用/遥控
    "RcInput",
    # 板级驱动
    "PressSen_Lpc2623_Ready",
    # 飞控入口
    "FlightLoop", "FlightSafety",
    # 控制
    "AutoAlt", "AltHold", "AttitudeControl", "RateControl", "MotorMixer",
    # 估计
    "AlphaBetaAlt", "AttitudeEstimate", "UserEuler", "TwoStage", "K3Baro",
    "BaroAltitude", "VerticalAccel", "VerticalFilter",
    # 测量
    "BaroFixed", "BaroMeasure", "ImuMeasure",
    # 诊断/维护/历史对照
    "HeightEstUart", "BaroRawUart", "BaroCompUart", "AltCurveLog", "AzDiag",
    "AzHbLog", "AzSample", "K3Diag", "StateStats", "VfLogFormat",
    "BaroBdt", "BaroFixedBdt", "BaroTempBdt", "GroundDiag",
]
FLIGHT_PATHS = {
    "RcInput": "app",
    "PressSen_Lpc2623_Ready": "board",
    "FlightLoop": "flight", "FlightSafety": "flight",
    "AutoAlt": "flight/control", "AltHold": "flight/control",
    "AttitudeControl": "flight/control", "RateControl": "flight/control",
    "MotorMixer": "flight/control",
    "AlphaBetaAlt": "flight/estimation", "AttitudeEstimate": "flight/estimation",
    "UserEuler": "flight/estimation", "TwoStage": "flight/estimation",
    "K3Baro": "flight/estimation", "BaroAltitude": "flight/estimation",
    "VerticalAccel": "flight/estimation", "VerticalFilter": "flight/estimation",
    "BaroFixed": "flight/measurement", "BaroMeasure": "flight/measurement",
    "ImuMeasure": "flight/measurement",
    "HeightEstUart": "flight/diagnostics", "BaroRawUart": "flight/diagnostics",
    "BaroCompUart": "flight/diagnostics", "AltCurveLog": "flight/diagnostics",
    "AzDiag": "flight/diagnostics", "AzHbLog": "flight/diagnostics",
    "AzSample": "flight/diagnostics", "K3Diag": "flight/diagnostics",
    "StateStats": "flight/diagnostics", "VfLogFormat": "flight/diagnostics",
    "BaroBdt": "flight/diagnostics", "BaroFixedBdt": "flight/diagnostics",
    "BaroTempBdt": "flight/diagnostics", "GroundDiag": "flight/diagnostics",
}
SOURCE_PREFIX = "../../../../demo/vendor/Robin_24G_Car/"


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    p = Path(sys.argv[1])
    s = p.read_text(encoding="utf-8-sig")
    generated_sources = "\n".join(
        subdir.read_text(encoding="utf-8-sig")
        for subdir in p.parent.glob("**/subdir.mk")
    )

    # 更新仍保留平铺源文件列表的旧生成规则。
    for name, folder in FLIGHT_PATHS.items():
        s = s.replace(f"{SOURCE_PREFIX}{name}.c", f"{SOURCE_PREFIX}{folder}/{name}.c")
    include_root = f"-I{SOURCE_PREFIX.rstrip('/')}"
    includes = " ".join(f"-I{SOURCE_PREFIX}{folder}" for folder in sorted(set(FLIGHT_PATHS.values())))
    if f"{include_root}/flight " not in s:
        s = s.replace(f"{include_root} ", f"{include_root} {includes} ")

    for name in MODULES:
        folder = FLIGHT_PATHS.get(name)
        src = f"{SOURCE_PREFIX}{folder + '/' if folder else ''}{name}.c"
        if src in generated_sources:
            continue
        obj = f"./vendor/Robin_24G_Car/{name}.o"
        if src not in s:
            marker = "../../../../demo/vendor/Robin_24G_Car/UserRxdFunc.c \\\n"
            s = s.replace(marker, marker + src + " \\\n", 1)
        if obj not in s:
            marker = "./vendor/Robin_24G_Car/UserRxdFunc.o \\\n"
            s = s.replace(marker, marker + obj + " \\\n", 1)

        rule_start = f"vendor/Robin_24G_Car/{name}.o:"
        if rule_start not in s:
            base_start = s.find("vendor/Robin_24G_Car/UserRxdFunc.o:")
            base_end = s.find("\n\n", base_start)
            if base_start < 0 or base_end < 0:
                raise SystemExit("subdir.mk 缺少 UserRxdFunc 规则模板")
            base = s[base_start:base_end]
            rule = base.replace(f"{SOURCE_PREFIX}UserRxdFunc.c", src).replace("UserRxdFunc.o", f"{name}.o")
            s = s[:base_end] + "\n\n" + rule + s[base_end:]

    p.write_text(s, encoding="utf-8")
    print("patched", p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
