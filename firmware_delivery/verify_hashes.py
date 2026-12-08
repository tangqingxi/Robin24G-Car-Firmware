#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按 manifest 核验当前 baseline、辅助固件、历史和归档镜像。

当前 baseline 同时核对 BIN、ELF 和 map；辅助固件、历史和归档条目按条目
里声明的文件核对。只读文件，不烧录、不修改镜像。运行：
    python firmware_delivery/verify_hashes.py
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DELIVERY = ROOT / "firmware_delivery"


def sha256_of(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fp:
        for chunk in iter(lambda: fp.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest().upper()


def check(path: Path, entry: dict, role: str | None = None) -> bool:
    rel = path.relative_to(ROOT).as_posix()
    label = role or entry.get("role", path.name)
    size = entry["bytes"]
    sha = entry["sha256"]
    if not path.is_file():
        print(f"[缺失] {label}: {rel}")
        return False
    actual_size = path.stat().st_size
    actual_sha = sha256_of(path)
    ok = actual_size == size and actual_sha == sha.upper()
    print(("[OK]   " if ok else "[FAIL] ") + f"{label}: {rel}")
    if actual_size != size:
        print(f"       字节：期望 {size}，实际 {actual_size}")
    if actual_sha != sha.upper():
        print(f"       SHA256：期望 {sha}")
        print(f"               实际 {actual_sha}")
    return ok


def check_version(entry: dict) -> bool:
    """核对一个条目的 BIN、可选 ELF 和可选 map。"""
    ok = check(DELIVERY / entry["file"], entry)
    role = entry.get("role", Path(entry["file"]).name)
    if entry.get("elf"):
        sub = {"bytes": entry["elf_bytes"], "sha256": entry["elf_sha256"]}
        ok &= check(DELIVERY / entry["elf"], sub, role + " ELF")
    if entry.get("map"):
        sub = {"bytes": entry["map_bytes"], "sha256": entry["map_sha256"]}
        ok &= check(DELIVERY / entry["map"], sub, role + " map")
    return ok


def gate_baseline_elf(elf: Path) -> bool:
    """交付门禁：扫描正式 ELF 的 64 位乘除法运行库符号。"""
    gate = ROOT / "tools" / "check_tc32_elf.py"
    nm = Path("E:/Tools/TelinkIoTStudio/opt/tc32/bin/tc32-elf-nm.exe")
    if not gate.is_file() or not nm.is_file() or not elf.is_file():
        print("[参考-跳过] 无本地 ELF 门禁工具，跳过 64 位运行库扫描")
        return True
    r = subprocess.run([sys.executable, str(gate), "--elf", str(elf),
                        "--nm", str(nm)], capture_output=True, text=True, errors="replace")
    print(r.stdout.strip())
    return r.returncode == 0


def main() -> int:
    manifest = json.loads((DELIVERY / "manifest.json").read_text(encoding="utf-8"))
    current = manifest["current"]
    ok = True

    print("== 当前唯一飞控 baseline ==")
    for entry in current.values():
        ok &= check_version(entry)
    baseline = current.get("flight_baseline")
    if baseline and baseline.get("elf"):
        ok &= gate_baseline_elf(DELIVERY / baseline["elf"])

    print("== 台架诊断固件 ==")
    for entry in manifest.get("diagnostic", []):
        ok &= check_version(entry)

    print("== 辅助固件 ==")
    for entry in manifest.get("auxiliary", []):
        ok &= check_version(entry)

    print("== 历史镜像 ==")
    for entry in manifest.get("history", []):
        ok &= check_version(entry)

    print("== 归档镜像 ==")
    for entry in manifest.get("archive", []):
        ok &= check_version(entry)

    print("== 原始基线 ==")
    original_dir = ROOT / "firmware_baseline"
    original_manifest = json.loads(
        (original_dir / "manifest.json").read_text(encoding="utf-8"))
    for entry in original_manifest["files"]:
        if entry["file"].endswith(".bin"):
            ok &= check(original_dir / entry["target"] / entry["file"], entry)

    print("== IDE 烧录目录副本 ==")
    burn = manifest.get("burn", {})
    burn_dir = ROOT / burn.get("dir", "")
    checked = False
    for key in burn.get("copies", []):
        entry = current.get(key)
        if not entry:
            continue
        path = burn_dir / Path(entry["file"]).name
        if path.is_file():
            ok &= check(path, entry, entry.get("role", key) + "（烧录目录）")
            checked = True
    # IDE 构建目录的 ELF 和 map 名称与交付件不同，存在时也核对。
    base = next(iter(current.values()), None)
    if base and burn_dir.is_dir():
        elf = burn_dir / "TC_PLATFORM_SDK_122X.elf"
        if elf.is_file() and base.get("elf_sha256"):
            sub = {"bytes": base["elf_bytes"], "sha256": base["elf_sha256"]}
            ok &= check(elf, sub, "IDE ELF（烧录目录）")
            checked = True
        mp = burn_dir / Path(base.get("map", "")).name
        if mp.is_file() and base.get("map_sha256"):
            sub = {"bytes": base["map_bytes"], "sha256": base["map_sha256"]}
            ok &= check(mp, sub, "IDE map（烧录目录）")
            checked = True
    if not checked:
        print("[参考-缺失] 本地没有 IDE 烧录目录副本，可直接使用交付目录镜像。")

    print("\n交付镜像全部通过" if ok else "\n交付镜像存在不一致，请先核对再烧录。")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
