#!/usr/bin/env python3
"""从 Telink 配置在临时目录构建机载飞控并保留配套 ELF、BIN 和 map。"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

from check_bin_size import check_bin_size


def build(source_root, toolchain, out_dir, probe_library, extra_defines=None):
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
    c_options = options("c_compile_options")
    if "-DC_FLIGHT_CONTROL_EN=1" not in c_options:
        c_options.append("-DC_FLIGHT_CONTROL_EN=1")
    c_options.append("-DC_FLIGHT_BARO_EN=0")
    asm_options = options("asm_compile_options")
    libraries = [f"-l{library}" for library in target["linker_libraries"]]
    if probe_library:
        c_options.append("-DC_FLOAT_PROBE=1")
        for extra in (extra_defines or []):
            c_options.extend(extra.replace(",", " ").split())
        libraries.insert(0, probe_library)

    objects = []
    for source in sorted(sources):
        if source.name == "FloatProbe.c" and not probe_library:
            continue
        obj = out_dir / "obj" / source.relative_to(sdk).with_suffix(".o")
        obj.parent.mkdir(parents=True, exist_ok=True)
        compile_options = asm_options if source.suffix == ".S" else c_options
        run([gcc, *compile_options, "-c", "-o", obj, source])
        objects.append(obj)

    name = "Robin_24G_Car_float_probe_acceptance" if probe_library else target["name"]
    elf = out_dir / f"{name}.elf"
    bin_file = out_dir / f"{name}.bin"
    run([ld, *options("linker_options"), f"-Map={out_dir / (name + '.map')}",
         *[f"-L{path}" for path in options("linker_directories")],
         "-o", elf, *objects, *libraries])
    run([objcopy, "-O", "binary", elf, bin_file])
    run([sdk / "tools" / "tl_check_fw_tool" / "tl_check_fw2.exe", bin_file])
    if not check_bin_size(bin_file):
        raise ValueError(f"应用区容量检查失败：{bin_file}")
    print(f"{bin_file} {bin_file.stat().st_size} {hashlib.sha256(bin_file.read_bytes()).hexdigest().upper()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--toolchain", type=Path, default=Path(r"E:\Tools\TelinkIoTStudio\opt\tc32"))
    parser.add_argument("--out-dir", type=Path, help="构建输出的父目录，每次创建独立子目录")
    parser.add_argument("--probe-library", type=Path, help="启用 FloatProbe 并链接指定的软浮点库")
    parser.add_argument("--define", action="append", default=[], help="额外的 C 宏定义，可重复")
    args = parser.parse_args()
    root = args.source_root.resolve(strict=True)
    parent = args.out_dir.resolve() if args.out_dir else Path(tempfile.gettempdir()).resolve()
    if parent.is_relative_to(root):
        parser.error("构建输出必须放在源码目录外")
    parent.mkdir(parents=True, exist_ok=True)
    out_dir = Path(tempfile.mkdtemp(prefix="robin_tc32_", dir=parent))
    library = args.probe_library.resolve(strict=True) if args.probe_library else None
    build(root, args.toolchain.resolve(strict=True), out_dir, library, args.define)


if __name__ == "__main__":
    main()
