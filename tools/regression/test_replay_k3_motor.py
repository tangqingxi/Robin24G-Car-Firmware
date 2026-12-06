#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线 K3 回放工具回归：合成压力阶跃、旧/新限幅、比较 CSV 和摘要。"""
import csv
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / "tools/replay_k3_motor.py"


def make_log(path):
    start = 1_000_000
    step = 375_000                 # 24 MHz / 64 Hz
    lock_i = 640                   # 10 s
    rows = []
    for i in range(1281):          # 20 s
        tick = start + i * step
        rel = i / 64.0
        if i < lock_i:
            pressure = 1_013_250
            pwm = (150, 151, 152, 153)
        elif i < lock_i + 32:      # 0.5 s 内上升 100 Pa
            pressure = 1_013_250 + (i - lock_i) * 1000 // 32
            pwm = (200, 201, 202, 203)
        else:
            pressure = 1_023_250
            pwm = (200, 201, 202, 203)
        rows.append({"kind": "PM", "tick": tick, "pressure_tick": tick,
                     "seq": i + 1, "p_01pa": pressure,
                     "pwm0": pwm[0], "pwm1": pwm[1],
                     "pwm2": pwm[2], "pwm3": pwm[3],
                     "rel_s": f"{rel:.6f}"})
    rows.append({"kind": "MK", "tick": start + lock_i * step,
                 "seq": 1, "rel_s": f"{lock_i / 64.0:.6f}"})
    fields = ["kind", "tick", "pressure_tick", "seq", "p_01pa",
              "pwm0", "pwm1", "pwm2", "pwm3", "rel_s"]
    with open(path, "w", newline="", encoding="utf-8-sig") as fp:
        writer = csv.DictWriter(fp, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    tmp = Path(tempfile.gettempdir()) / (
        f"replay_k3_test_{os.getpid()}_{os.urandom(3).hex()}")
    tmp.mkdir()
    log = tmp / "bench.csv"
    out = tmp / "compare.csv"
    make_log(log)
    proc = subprocess.run(
        [sys.executable, str(TOOL), "--csv", str(log), "--out", str(out)],
        text=True, encoding="utf-8", errors="replace", capture_output=True)
    print(proc.stdout)
    if proc.returncode:
        print(proc.stderr)
        raise SystemExit("replay tool failed")
    assert out.exists(), "比较 CSV 未生成"
    with open(out, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) > 1000, len(rows)
    assert "old_req_pwm" in rows[0] and "new_req_pwm" in rows[0]
    assert "bench_pwm0" in rows[0] and "bench_pa" in rows[0]
    assert any(r["old_req_pwm"] != r["new_req_pwm"] for r in rows), \
        "两版请求 PWM 没有差异"
    assert "压力：" in proc.stdout and "（升）" in proc.stdout
    assert "估计垂速：" in proc.stdout and "（下降）" in proc.stdout
    assert "旧版首次 ±40：" in proc.stdout
    assert "未触及" not in proc.stdout
    assert "两版请求 PWM 首次不同：" in proc.stdout
    assert "未出现" not in proc.stdout
    print("PASS replay k3 motor: pressure step, old/new limit, "
          "comparison CSV, summary")
    for p in tmp.iterdir():
        p.unlink()
    tmp.rmdir()
    return 0


if __name__ == "__main__":
    sys.exit(main())
