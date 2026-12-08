#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TC32 ELF 门禁正反例回归。"""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
GATE = ROOT / "tools" / "check_tc32_elf.py"
NM = r"E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-nm.exe"


def run_gate(elf):
    return subprocess.run([sys.executable, str(GATE), "--elf", str(elf),
                           "--nm", NM], capture_output=True, text=True, errors="replace")


def main():
    # 旧 3987bb9 的正式 ELF 必须被抓住。
    with tempfile.TemporaryDirectory() as td:
        old = Path(td) / "old.elf"
        data = subprocess.run(
            ["git", "-C", str(ROOT), "show",
             "3987bb9:firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.elf"],
            capture_output=True)
        if data.returncode != 0:
            raise SystemExit("无法从 git 读取 3987bb9 归档 ELF")
        old.write_bytes(data.stdout)
        r = run_gate(old)
        if r.returncode == 0:
            raise SystemExit(f"旧 3987bb9 ELF 未触发门禁：{r.stdout}")
        if "muldi3" not in r.stdout:
            raise SystemExit(f"旧 ELF 失败原因不明确：{r.stdout}")
        print("PASS elf gate negative: 3987bb9 rejected")

    # 新正式 ELF 必须通过。
    new = (ROOT / "firmware_delivery" / "versions" / "flight_baseline"
           / "Robin_24G_Car_Flash.elf")
    r = run_gate(new)
    if r.returncode != 0:
        raise SystemExit(f"新正式 ELF 未通过门禁：{r.stdout}{r.stderr}")
    print("PASS elf gate positive: current flight_baseline ELF")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
