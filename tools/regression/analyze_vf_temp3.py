#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三份静置 CSV：原始温补与温度三点平均温补的离线对照。"""
import csv
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CLI = Path(r"E:\tmp\baro_temp_cli.exe")
FILES = [
    ROOT / "data" / "logs" / "vf_20261126_200720.csv",
    ROOT / "data" / "logs" / "vf_20261126_201410.csv",
    ROOT / "data" / "logs" / "vf_20261126_202601.csv",
]


def compile_cli():
    src = ROOT / "tools" / "regression" / "baro_temp_cli.c"
    cmd = ["gcc", "-std=c99", "-O2", "-DFLIGHT_HOST_TEST=1",
           "-DBARO_BDT_HOST_TEST=1",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'common'}",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'demo' / 'vendor' / 'Robin_24G_Car'}",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'demo' / 'vendor' / 'Robin_24G_Car' / 'flight' / 'measurement'}",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'demo' / 'vendor' / 'Robin_24G_Car' / 'flight' / 'estimation'}",
           str(src), "-o", str(CLI)]
    subprocess.run(cmd, check=True)


def compensate(pairs):
    inp = "\n".join(f"{p} {t}" for p, t in pairs) + "\n"
    out = subprocess.run([str(CLI)], input=inp, text=True,
                         capture_output=True, check=True).stdout.split()
    return [int(x) for x in out]


def altitude(comp):
    zero = sum(comp[:32]) / min(32, len(comp))
    return [round((c - zero) * 85 / 10) for c in comp]


def stats(path):
    rows = [r for r in csv.DictReader(open(path, encoding="utf-8-sig"))
            if r["kind"] == "HBV" and int(r["valid"])]
    hist, last_tt, smooth = [], None, []
    for r in rows:
        tt = int(r["temp_tick"])
        if tt != last_tt:
            last_tt = tt
            hist.append(int(r["temp_raw"]))
            hist = hist[-3:]
        smooth.append(sum(hist) / len(hist))
    raw_pairs = [(int(r["raw_pressure"]), int(r["temp_raw"])) for r in rows]
    avg_pairs = [(int(r["raw_pressure"]), int(round(s))) for r, s in zip(rows, smooth)]
    raw = altitude(compensate(raw_pairs))
    avg = altitude(compensate(avg_pairs))
    vz = [float(r["vz_mps"]) for r in csv.DictReader(open(path, encoding="utf-8-sig"))
          if r["kind"] == "VF"]
    def jumps(v):
        return [abs(v[i + 1] - v[i]) for i in range(len(v) - 1)]
    print(path.name)
    print(f"  samples={len(rows)} span={float(rows[-1]['rel_s'])-float(rows[0]['rel_s']):.1f}s")
    for name, v in (("raw", raw), ("avg3", avg)):
        j = jumps(v)
        print(f"  {name}: hb {min(v)}..{max(v)} mm, "
              f"jump max={max(j)} n>5={sum(1 for x in j if x > 5)}, "
              f"drift={v[-1]-v[0]} mm")
    print(f"  vz mean={sum(vz)/len(vz):.4f} pp={max(vz)-min(vz):.4f} m/s")


if __name__ == "__main__":
    compile_cli()
    for f in FILES:
        stats(f)
