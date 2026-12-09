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


def run_gate_default_nm(elf):
    # 与 IoT Studio 普通构建相同的调用方式：不显式指定 nm，走默认路径/PATH。
    return subprocess.run([sys.executable, str(GATE), "--elf", str(elf)],
                          capture_output=True, text=True, errors="replace")


def main():
    # 旧 3987bb9 的正式 ELF 必须被抓住；用普通构建的默认 nm 路径验证。
    with tempfile.TemporaryDirectory() as td:
        old = Path(td) / "old.elf"
        data = subprocess.run(
            ["git", "-C", str(ROOT), "show",
             "3987bb9:firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.elf"],
            capture_output=True)
        if data.returncode != 0:
            raise SystemExit("无法从 git 读取 3987bb9 归档 ELF")
        old.write_bytes(data.stdout)
        r = run_gate_default_nm(old)
        if r.returncode == 0:
            raise SystemExit(f"旧 3987bb9 ELF 未触发门禁：{r.stdout}")
        if "muldi3" not in r.stdout:
            raise SystemExit(f"旧 ELF 失败原因不明确：{r.stdout}")
        print("PASS elf gate negative: 3987bb9 rejected (default nm)")

    # IoT Studio 工程必须把门禁挂到普通 post-build。
    targets = (ROOT / "telink_b85m_platform_src1015" / "project" /
               "tlsr_tc32" / "tc122x" / "makefile.targets").read_text(
                   encoding="utf-8")
    if "check_tc32_elf.py" not in targets or \
            "post-build: $(FLIGHT_MAP) $(ELF_GATE_STAMP)" not in targets:
        raise SystemExit("IoT Studio makefile.targets 未接入 ELF 门禁")
    print("PASS elf gate: IoT Studio post-build hook present")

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
