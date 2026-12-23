#!/usr/bin/env python3
"""检查最终 .bin 的大小上限；超限返回非零，调用方不得继续发布。

应用固件从片内 Flash 地址 0x4000 开始存放，到 0xF000 之前必须结束
（0xF000 起为 bootloader/参数区）。因此默认上限为 0xF000-0x4000=0xB000，
即 45056 字节；这里判断的是“起始地址+镜像大小”是否越过末尾地址，
而不是单纯比较文件字节数，便于直接对照链接脚本的地址布局。
"""
import argparse
import sys
from pathlib import Path

APP_BASE = 0x4000   # 应用区起始 Flash 地址
APP_END = 0xF000    # 应用区结束（不含）Flash 地址
DEFAULT_LIMIT = APP_END - APP_BASE   # 允许的镜像字节数（0xB000）


def check_bin_size(path: Path, limit: int = DEFAULT_LIMIT) -> bool:
    """返回 True 表示镜像能在应用区内放下；False 表示越界。"""
    size = path.stat().st_size
    end = APP_BASE + size
    max_end = APP_BASE + limit
    if end > max_end:
        print(f"[超限] {path}: 0x{APP_BASE:04X}+{size}=0x{end:05X} > "
              f"0x{max_end:05X}")
        return False
    print(f"[尺寸通过] {path}: 0x{APP_BASE:04X}+{size}=0x{end:05X} <= "
          f"0x{max_end:05X}，剩余 {max_end - end} 字节")
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("bin", type=Path)
    ap.add_argument("--limit", type=int, default=DEFAULT_LIMIT)
    args = ap.parse_args()
    if not args.bin.is_file():
        print(f"[缺失] {args.bin}")
        return 2
    return 0 if check_bin_size(args.bin, args.limit) else 1


if __name__ == "__main__":
    raise SystemExit(main())
