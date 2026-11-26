#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vf_plot 断线阈值回归：实际 CSV、VF 缺帧、HBV 1/8 Hz 和无效点。"""
import csv
import os
import queue
import sys
from pathlib import Path

os.environ["VF_HEADLESS"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from vf_plot import VfPlot
import matplotlib
matplotlib.use("Agg")
import numpy as np
import matplotlib.pyplot as plt


class W:
    sample_queue = queue.Queue()
    error = None

    def stop(self):
        pass

    def join(self, timeout=None):
        pass


def make_plot(records):
    p = VfPlot(W(), "unused.csv", 20)
    p.build()
    p.records = records
    return p


def rec(kind, x, valid=1):
    return {"kind": kind, "rel_s": x, "valid": valid,
            "hb_m": 1.0, "h_m": 1.0, "vz_mps": 0.0}


def main():
    p = make_plot([])
    # VF 正常 0.10 s 连线，缺一帧 0.20 s 断开；valid=0 留空。
    for x in (0.0, 0.1, 0.2, 0.4, 0.5, 0.6):
        p.records.append(rec("VF", x, 0 if x == 0.5 else 1))
    xs, ys = p._series("VF", "h_m")
    finite = np.isfinite(ys)
    assert finite.sum() >= 3
    assert np.isnan(ys[list(xs).index(0.5)])

    # HBV 8 Hz：正常 0.125 s，缺一帧 0.25 s 断开。
    q = make_plot([])
    for x in (0.0, 0.125, 0.25, 0.5, 0.625):
        q.records.append(rec("HBV", x))
    xs, ys = q._series("HBV", "hb_m")
    assert np.isnan(ys[list(xs).index(0.5)])

    # HBV 1 Hz：正常 1 s，缺一帧 2 s 断开。
    r = make_plot([])
    for x in (0.0, 1.0, 2.0, 4.0, 5.0):
        r.records.append(rec("HBV", x))
    xs, ys = r._series("HBV", "hb_m")
    assert np.isnan(ys[list(xs).index(4.0)])

    # 实际 CSV：三条曲线都应有连续线段。
    path = Path(r"E:\泡沫纸飞机\code\data\logs\vf_20261126_183721.csv")
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    s = make_plot([])
    for row in rows:
        s.records.append({
            "kind": row["kind"], "rel_s": float(row["rel_s"]),
            "valid": int(row["valid"]), "hb_m": float(row["hb_m"] or 0),
            "h_m": float(row["h_m"] or 0), "vz_mps": float(row["vz_mps"] or 0),
        })
    for kind, key in (("HBV", "hb_m"), ("VF", "h_m"), ("VF", "vz_mps")):
        xs, ys = s._series(kind, key)
        assert len(xs) >= 2 and np.isfinite(ys).sum() >= 2
    print("PASS vf plot: actual CSV, VF/HBV gaps, invalid points")
    return 0


if __name__ == "__main__":
    sys.exit(main())
