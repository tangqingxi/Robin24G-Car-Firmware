#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TC32 ELF 64 位乘除法运行库门禁。

扫描整个 ELF 符号表；出现未经验证的 64 位乘/除/模运行库符号即失败。
普通 32 位整数除法（__divsi3/__udivsi3）和编译期常量不在此列。
"""
import argparse
import subprocess
import sys
from pathlib import Path

FORBIDDEN = (
    "__muldi3", "__divdi3", "__udivdi3", "__moddi3", "__umoddi3",
    "__multi3", "__divmoddi4", "__udivmoddi4",
    "__aeabi_ldivmod", "__aeabi_uldivmod",
)


def check_elf(elf, nm):
    elf = Path(elf)
    if not elf.exists():
        return f"ELF 不存在：{elf}"
    # IoT Studio 普通构建一般把 tc32-elf-nm 放在 PATH；独立构建显式传入。
    nm_exe = str(nm)
    if not Path(nm_exe).exists():
        nm_exe = "tc32-elf-nm"
    try:
        result = subprocess.run([nm_exe, str(elf)], capture_output=True,
                                text=True, errors="replace")
    except OSError as exc:
        return f"nm 无法执行：{exc}"
    if result.returncode != 0:
        return f"nm 失败：{result.stderr.strip()}"
    symbols = set()
    for line in result.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            symbols.add(parts[2])
    bad = sorted(s for s in FORBIDDEN if s in symbols)
    if bad:
        return f"发现未验证的 64 位运行库调用：{', '.join(bad)}"
    return ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", required=True, help="待检查的 ELF")
    ap.add_argument("--nm", default=(
        r"E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-nm.exe"))
    args = ap.parse_args()
    err = check_elf(args.elf, args.nm)
    if err:
        print(f"FAIL TC32 ELF gate: {err}")
        return 1
    print(f"PASS TC32 ELF gate: {args.elf}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
