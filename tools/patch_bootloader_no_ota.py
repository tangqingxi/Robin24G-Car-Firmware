#!/usr/bin/env python3
"""无 OTA bootloader：从 subdir.mk 的 C_SRCS/OBJS 列表移除 ota_boot。

makefile 的源码/目标列表以反斜杠续行，每个块以空行结束。本脚本只在这两个
块内保留不含 ota_boot 的条目，并去掉最后一项行尾的续行反斜杠，
其余行原样写回，不改变编译选项和其他源文件。
"""
import argparse
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("mk")
args = ap.parse_args()
p = Path(args.mk)
lines = p.read_text(encoding="utf-8").splitlines()


def filter_block(start_prefix):
    """处理一个以反斜杠续行的列表块，剔除条目名中含 ota_boot 的行。"""
    out = []
    i = 0
    while i < len(lines):
        line = lines[i]
        if line.startswith(start_prefix):
            out.append(line)
            i += 1
            kept = []
            while i < len(lines):
                cur = lines[i]
                if cur.strip() == "":
                    break       # 空行是列表块结束标志
                if "ota_boot" not in cur:
                    kept.append(cur)
                i += 1
            for j, item in enumerate(kept):
                if j == len(kept) - 1:
                    out.append(item.rstrip(" \\"))   # 最后一项不再续行
                else:
                    out.append(item)
            continue
        out.append(line)
        i += 1
    return out


lines = filter_block("C_SRCS +=")
lines = filter_block("OBJS +=")
p.write_text("\n".join(lines) + "\n", encoding="utf-8")
print("patched", p)
