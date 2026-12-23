#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TC32 ELF 门禁正反例回归。

门禁扫描 ELF 符号，防止未经验证的 64 位乘除法运行库被链接进固件：
这些调用在 TC32 上可能缺失或耗时过长，飞行中会拖垮控制拍。
覆盖旧归档 ELF 必须被拒、当前正式 ELF 必须通过，以及 make 在门禁
失败后不得留下可烧录 BIN。
"""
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
    # 与 IoT Studio 普通构建相同的调用方式：不显式指定 nm，
    # 让门禁走默认路径或 PATH，验证实际构建环境可用。
    return subprocess.run([sys.executable, str(GATE), "--elf", str(elf)],
                          capture_output=True, text=True, errors="replace")


def main():
    # 旧 3987bb9 的正式 ELF 含 64 位乘除运行库，必须被门禁抓住；
    # 用普通构建的默认 nm 路径验证，确保不是靠额外参数才失败。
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

    # IoT Studio 工程必须把门禁挂在 BIN 生成之前，而不是只挂 post-build。
    targets = (ROOT / "telink_b85m_platform_src1015" / "project" /
               "tlsr_tc32" / "tc122x" / "makefile.targets").read_text(
                   encoding="utf-8")
    if "check_tc32_elf.py" not in targets or \
            "Robin_24G_Car_Flash.bin: $(ELF_GATE_STAMP)" not in targets or \
            "post-build: $(FLIGHT_MAP) $(ELF_GATE_STAMP)" not in targets:
        raise SystemExit("IoT Studio makefile.targets 未在 BIN 前接入 ELF 门禁")
    print("PASS elf gate: IoT Studio BIN dependency hook present")

    # 行为验证：门禁作为 BIN 前置依赖，失败时 make 必须停止，
    # 且不生成可烧录 BIN。
    make = Path(r"E:\Tools\TelinkIoTStudio\bin\make.exe")
    if not make.is_file():
        print("SKIP make no-bin test: make.exe not found")
        return 0
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        old = td / "app.elf"
        data = subprocess.run(
            ["git", "-C", str(ROOT), "show",
             "3987bb9:firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.elf"],
            capture_output=True)
        old.write_bytes(data.stdout)
        (td / "Makefile").write_text(
            "all: app.bin\n"
            "app.bin: app.elf gate.stamp\n"
            "\tcp app.elf app.bin\n"
            "gate.stamp: app.elf\n"
            f'\t"{Path(sys.executable).as_posix()}" "{GATE.as_posix()}" '
            f'--elf app.elf --nm "{Path(NM).as_posix()}"\n'
            "\ttouch gate.stamp\n",
            encoding="utf-8")
        r = subprocess.run([str(make), "-f", "Makefile"], cwd=td,
                           capture_output=True, text=True,
                           errors="replace")
        if r.returncode == 0:
            raise SystemExit("旧 ELF 的 make 门禁未失败")
        if (td / "app.bin").exists():
            raise SystemExit("门禁失败后仍生成了可烧录 BIN")
        print("PASS elf gate: failed gate produces no burnable BIN")

    # 当前正式 ELF 不依赖 64 位乘除运行库，必须通过门禁。
    new = (ROOT / "firmware_delivery" / "versions" / "flight_baseline"
           / "Robin_24G_Car_Flash.elf")
    r = run_gate(new)
    if r.returncode != 0:
        raise SystemExit(f"新正式 ELF 未通过门禁：{r.stdout}{r.stderr}")
    print("PASS elf gate positive: current flight_baseline ELF")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
