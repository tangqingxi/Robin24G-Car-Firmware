#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两份 vf CSV 的温度三点平均离线对照（只用 HBV 行）。"""
import csv
import sys
from pathlib import Path

FILES = [
    r"E:\泡沫纸飞机\code\data\logs\vf_20261126_200720.csv",
    r"E:\泡沫纸飞机\code\data\logs\vf_20261126_201410.csv",
]


def analyze(path):
    rows = [r for r in csv.DictReader(open(path, encoding="utf-8-sig"))
            if r["kind"] == "HBV" and int(r["valid"])]
    hist = []
    last_temp_tick = None
    out = []
    for r in rows:
        t = int(r["temp_raw"])
        tt = int(r["temp_tick"])
        if tt != last_temp_tick:
            last_temp_tick = tt
            hist.append(t)
            hist = hist[-3:]
        smooth = sum(hist) / len(hist)
        out.append((float(r["rel_s"]), int(r["raw_pressure"]),
                    int(r["comp_pressure"]), t, smooth,
                    int(round(float(r["hb_m"]) * 1000))))
    temp = [x[3] for x in out]
    smooth = [x[4] for x in out]
    p = [x[2] for x in out]
    hb = [x[5] for x in out]
    jumps = [abs(p[i + 1] - p[i]) for i in range(len(p) - 1)]
    print(path)
    print(f"  HBV={len(out)} span={out[-1][0]-out[0][0]:.1f}s")
    print(f"  temp_raw min/max={min(temp)}/{max(temp)} span={max(temp)-min(temp)}")
    print(f"  temp_3pt min/max={min(smooth):.1f}/{max(smooth):.1f}")
    print(f"  comp_p min/max={min(p)}/{max(p)} jumps>3={sum(1 for x in jumps if x>3)} maxjump={max(jumps)}")
    print(f"  hb min/max={min(hb)}/{max(hb)} mm")
    print(f"  first/last hb={hb[0]}/{hb[-1]} mm drift={hb[-1]-hb[0]} mm")


if __name__ == "__main__":
    for f in FILES:
        analyze(f)
