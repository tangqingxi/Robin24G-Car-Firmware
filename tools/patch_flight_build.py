#!/usr/bin/env python3
"""把拆分后的机载飞控模块写入 TC32 生成的 subdir.mk。

构建目录被 .gitignore 忽略；IoT Studio 每次重新生成 Makefile 后，
subdir.mk 只保留旧的模块列表，因此需要本脚本补入新增的源文件、目标文件
和编译规则。脚本以 UserRxdFunc 的生成模板为锚点，保持生成器原有格式。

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
    # 飞控入口、手动给定、Altitude 垂向控制与统一姿态/推力给定
    "FlightLoop", "FlightSafety", "ManualSetpoint", "Altitude_mc_pos_control",
    "AttitudeThrustSetpoint", "McAttControl", "McRateControl",
    "ControlAllocator", "MotorPwmSetpoint",
    # 混控（保留给后续控制器）
    "MotorMixer",
    # 估计
    "AttitudeEstimate", "UserEuler", "BaroVerticalEstimate", "BaroHb",
    # 测量
    "BaroFixed", "BaroMeasure", "ImuMeasure", "BaroTelemetry",
    "BaroPwmLinearComp", "AttitudeTelemetry", "AttitudeKpBench",
]
FLIGHT_PATHS = {
    "RcInput": "app",
    "PressSen_Lpc2623_Ready": "board",
    "FlightLoop": "flight", "FlightSafety": "flight",
    "ManualSetpoint": "flight",
    "Altitude_mc_pos_control": "flight/control",
    "AttitudeThrustSetpoint": "flight/control",
    "McAttControl": "flight/control", "McRateControl": "flight/control",
    "ControlAllocator": "flight/control",
    "MotorPwmSetpoint": "flight/control",
    "MotorMixer": "flight/control",
    "AttitudeEstimate": "flight/estimation", "UserEuler": "flight/estimation",
    "BaroVerticalEstimate": "flight/estimation", "BaroHb": "flight/measurement",
    "BaroFixed": "flight/measurement", "BaroMeasure": "flight/measurement",
    "ImuMeasure": "flight/measurement", "BaroTelemetry": "flight/measurement",
    "BaroPwmLinearComp": "flight/measurement",
    "AttitudeTelemetry": "flight/measurement",
    "AttitudeKpBench": "flight/measurement",
}
SOURCE_PREFIX = "../../../../demo/vendor/Robin_24G_Car/"


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    p = Path(sys.argv[1])
    s = p.read_text(encoding="utf-8-sig")
    # 从含 sources.mk 的工程根搜索所有 subdir.mk，才能看到 flight/measurement
    # 等兄弟目录中已生成的规则，避免把模块重复加入 app 规则。
    search_root = p.parent
    for parent in p.parents:
        if (parent / "sources.mk").is_file():
            search_root = parent
            break
    generated_sources = "\n".join(
        subdir.read_text(encoding="utf-8-sig")
        for subdir in search_root.glob("**/subdir.mk")
    )

    # 更新仍保留平铺源文件列表的旧生成规则。
    for name, folder in FLIGHT_PATHS.items():
        s = s.replace(f"{SOURCE_PREFIX}{name}.c", f"{SOURCE_PREFIX}{folder}/{name}.c")
    include_root = f"-I{SOURCE_PREFIX.rstrip('/')}"
    includes = " ".join(f"-I{SOURCE_PREFIX}{folder}" for folder in sorted(set(FLIGHT_PATHS.values())))
    if f"{include_root}/flight " not in s:
        s = s.replace(f"{include_root} ", f"{include_root} {includes} ")

    # 新版 Eclipse 规则带 app/ 前缀，旧扁平布局没有，这里都兼容。
    # make 行续接符用 chr() 拼接，避免源码里的反斜杠转义歧义。
    # 后续以 UserRxdFunc 的源文件、目标文件和规则作为插入锚点。
    cont = " " + chr(92) + chr(10)
    blank = chr(10) + chr(10)
    source_markers = (
        f"{SOURCE_PREFIX}app/UserRxdFunc.c" + cont,
        f"{SOURCE_PREFIX}UserRxdFunc.c" + cont,
    )
    object_markers = (
        "./vendor/Robin_24G_Car/app/UserRxdFunc.o" + cont,
        "./vendor/Robin_24G_Car/UserRxdFunc.o" + cont,
    )
    rule_markers = (
        "vendor/Robin_24G_Car/app/UserRxdFunc.o:",
        "vendor/Robin_24G_Car/UserRxdFunc.o:",
    )

    def find_marker(text, markers):
        for marker in markers:
            if marker in text:
                return marker
        return None

    source_marker = find_marker(s, source_markers)
    object_marker = find_marker(s, object_markers)
    if source_marker is None or object_marker is None:
        raise SystemExit("subdir.mk 缺少 UserRxdFunc 模板")

    for name in MODULES:
        folder = FLIGHT_PATHS.get(name)
        src = f"{SOURCE_PREFIX}{folder + '/' if folder else ''}{name}.c"
        if src in generated_sources:
            continue
        # 目标文件沿用旧扁平路径命名，由规则自身决定实际编译目录。
        obj = f"./vendor/Robin_24G_Car/{name}.o"
        if src not in s:
            s = s.replace(source_marker, source_marker + src + cont, 1)
        if obj not in s:
            s = s.replace(object_marker, object_marker + obj + cont, 1)

        rule_start = f"vendor/Robin_24G_Car/{name}.o:"
        if rule_start not in s:
            base_start = -1
            for marker in rule_markers:
                base_start = s.find(marker)
                if base_start >= 0:
                    break
            base_end = s.find(blank, base_start) if base_start >= 0 else -1
            if base_start < 0 or base_end < 0:
                raise SystemExit("subdir.mk 缺少 UserRxdFunc 规则模板")
            base = s[base_start:base_end]
            target = base.split(":", 1)[0]
            rule = base.replace(target + ":", rule_start, 1)
            for marker in source_markers:
                rule = rule.replace(marker[:-len(cont)], src)
            s = s[:base_end] + blank + rule + s[base_end:]

    p.write_text(s, encoding="utf-8")
    print("patched", p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
