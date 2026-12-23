#!/usr/bin/env python3
"""从 Telink 配置在临时目录构建机载飞控并保留配套 ELF、BIN 和 map。

无参数直接运行时使用 `TC_PLATFORM_SDK_122X_cmake.json` 中
`Robin_24G_Car_Flash` 的默认配置：飞控和气压链路开启，压力 64 Hz /
OSR8，温度 1 Hz / OSR1。需要临时对照时再用 --define 覆盖。

编译前先调用 tools 下的生成器，把 FlightTuning.h 的物理参数写成四个
整数头：BaroVerticalAlpha.h、ManualSetpointTuning.h、
AltitudeMcPosControlTuning.h、McControlTuning.h。固件逐拍路径只读这些头，
不执行浮点，所以必须在编译前生成。随后依次编译、链接、生成 BIN，
并通过应用区容量检查、TL 固件校验和 ELF 64 位乘除运行库门禁。
构建输出必须位于源码树之外的独立子目录，避免生成物污染仓库。
"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from check_bin_size import check_bin_size


def build(source_root, toolchain, out_dir, extra_defines=None):
    sdk = source_root / "telink_b85m_platform_src1015"
    config = sdk / "cmake_configs" / "TC_PLATFORM_SDK_122X_cmake.json"
    targets = json.loads(config.read_text(encoding="utf-8"))["targets"]
    target = next(target for target in targets if target["name"] == "Robin_24G_Car_Flash")
    sources = set()
    for relative in target["directories"]:
        path = sdk / relative
        if path.is_dir():
            sources.update(path.rglob("*.c"))
            sources.update(path.rglob("*.S"))
        elif path.is_file():
            sources.add(path)
        else:
            raise FileNotFoundError(path)

    def options(key):
        return [value.replace("${CMAKE_CURRENT_SOURCE_DIR}", sdk.as_posix())
                for value in target[key]]

    def run(command):
        print(subprocess.list2cmdline([str(arg) for arg in command]), flush=True)
        subprocess.run(command, cwd=out_dir, check=True)

    gcc = toolchain / "bin" / "tc32-elf-gcc.exe"
    ld = toolchain / "bin" / "tc32-elf-ld.exe"
    objcopy = toolchain / "bin" / "tc32-elf-objcopy.exe"
    # 默认飞控/气压开关全部来自工程配置；这里只追加显式 --define 覆盖。
    c_options = options("c_compile_options")
    for extra in (extra_defines or []):
        c_options.extend(extra.replace(",", " ").split())
    asm_options = options("asm_compile_options")
    libraries = [f"-l{library}" for library in target["linker_libraries"]]
    # 垂向低通系数由 FlightTuning.h 的截止频率在构建期生成；
    # 固件无软浮点，逐拍只使用生成头里的整数。
    gen = source_root / "tools" / "gen_vertical_alpha.py"
    tuning = sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" / "FlightTuning.h"
    alpha_h = (sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" /
               "estimation" / "BaroVerticalAlpha.h")
    run([sys.executable, gen, "--flight-tuning", tuning, "--out", alpha_h])

    # 手动给定的物理参数（度、rad/s、m/s）在构建期换算为整数常量；
    # 正式编译只读生成头，避免主机与目标机的浮点差异。
    gen_manual = source_root / "tools" / "gen_manual_setpoint.py"
    manual_h = (sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" /
                "ManualSetpointTuning.h")
    model_h = (sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" /
               "model.h")
    run([sys.executable, gen_manual, "--flight-tuning", tuning,
         "--model", model_h, "--out", manual_h])

    # Altitude 垂向 P–PID 的物理增益在构建期换算成整数，供定高控制逐拍读取。
    gen_alt = source_root / "tools" / "gen_altitude_control.py"
    alt_h = (sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" /
             "control" / "AltitudeMcPosControlTuning.h")
    run([sys.executable, gen_alt, "--flight-tuning", tuning,
         "--out", alt_h])

    # 姿态 P 与角速度 PID 的物理增益在构建期换算成整数，供姿态控制逐拍读取。
    gen_mc = source_root / "tools" / "gen_mc_control.py"
    mc_h = (sdk / "demo" / "vendor" / "Robin_24G_Car" / "flight" /
            "control" / "McControlTuning.h")
    run([sys.executable, gen_mc, "--flight-tuning", tuning,
         "--out", mc_h])

    objects = []
    for source in sorted(sources):
        obj = out_dir / "obj" / source.relative_to(sdk).with_suffix(".o")
        obj.parent.mkdir(parents=True, exist_ok=True)
        compile_options = asm_options if source.suffix == ".S" else c_options
        run([gcc, *compile_options, "-c", "-o", obj, source])
        objects.append(obj)

    name = target["name"]
    elf = out_dir / f"{name}.elf"
    bin_file = out_dir / f"{name}.bin"
    run([ld, *options("linker_options"), f"-Map={out_dir / (name + '.map')}",
         *[f"-L{path}" for path in options("linker_directories")],
         "-o", elf, *objects, *libraries])
    run([objcopy, "-O", "binary", elf, bin_file])
    run([sdk / "tools" / "tl_check_fw_tool" / "tl_check_fw2.exe", bin_file])
    if not check_bin_size(bin_file):
        raise ValueError(f"应用区容量检查失败：{bin_file}")
    # 交付门禁：ELF 不允许未经验证的 64 位乘除法运行库调用。
    # 这些运行库在 TC32 上可能缺失或耗时过长，飞行中调用会造成控制拍超时。
    run([sys.executable, source_root / "tools" / "check_tc32_elf.py",
         "--elf", elf,
         "--nm", toolchain / "bin" / "tc32-elf-nm.exe"])
    print(f"{bin_file} {bin_file.stat().st_size} {hashlib.sha256(bin_file.read_bytes()).hexdigest().upper()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--toolchain", type=Path, default=Path(r"E:\Tools\TelinkIoTStudio\opt\tc32"))
    parser.add_argument("--out-dir", type=Path, help="构建输出的父目录，每次创建独立子目录")
    parser.add_argument("--define", action="append", default=[], help="额外的 C 宏定义，可重复")
    args = parser.parse_args()
    root = args.source_root.resolve(strict=True)
    parent = args.out_dir.resolve() if args.out_dir else Path(tempfile.gettempdir()).resolve()
    # 输出目录不能落在源码树内，否则中间文件和生成头会污染仓库。
    if parent.is_relative_to(root):
        parser.error("构建输出必须放在源码目录外")
    parent.mkdir(parents=True, exist_ok=True)
    out_dir = Path(tempfile.mkdtemp(prefix="robin_tc32_", dir=parent))
    build(root, args.toolchain.resolve(strict=True), out_dir, args.define)


if __name__ == "__main__":
    main()
