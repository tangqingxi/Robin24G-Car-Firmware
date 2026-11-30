#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两级互补滤波：真实升降段回放（1 Hz 与 4 Hz 气压）。"""
import csv
import sys
from pathlib import Path

ROOT = Path(r"E:\泡沫纸飞机\code")
sys.path.insert(0, str(ROOT / "tools" / "regression"))
import two_stage_complementary_replay as t  # noqa: E402

OUT = ROOT / "data" / "logs" / "two_stage_real_metrics.csv"


def table(est, a, b):
    z = [h for t, h, *_ in est if a <= t <= b]
    return sum(z) / len(z) if z else 0.0


def main():
    rows = []
    az, hb = t.load_azhb(ROOT / "data/logs/azhb_20261126_130906.csv")
    az = [(x, y) for x, y in az if 40 <= x <= 90]
    hb = [(x, y) for x, y in hb if 40 <= x <= 90]
    h0 = hb[0][1]
    ests = {
        "baro": [(x, h, v) for x, h, v in t.pure_baro(az, hb, 5)],
        "two": [(x, h, v) for x, h, v, _ in t.two_stage(az, hb, h0, 0.95, 0.95, 8)],
    }
    vf = t.run_vf(az, hb, h0)
    ests["vf"] = [(x, h, v) for x, k, h, v in vf if k == "AZ"]
    for name, e in ests.items():
        g = table(e, 46, 53)
        d = table(e, 57, 68)
        r = table(e, 75, 90)
        vz = [v for x, h, v in e if 46 <= x <= 53]
        rows.append([name, "1Hz", d - g, r - g, max(abs(v) for v in vz)])
        print(name, "1Hz table", round(d - g, 3), "return", round(r - g, 3))
    # 4 Hz 日志：AZ 只有约 10 Hz，按保持方式回放。
    az4, hb4 = t.load_vf(ROOT / "data/logs/vf_20261126_212654.csv")
    if az4 and hb4:
        h0 = hb4[0][1]
        for name, e in (("baro", [(x, h, v) for x, h, v in t.pure_baro(az4, hb4, 5)]),
                        ("two", [(x, h, v) for x, h, v, _ in t.two_stage(az4, hb4, h0, 0.95, 0.95, 8)])):
            hz = [h for _, h, _ in e]
            vz = [v for _, _, v in e]
            rows.append([name, "4Hz", max(hz) - min(hz), "", max(abs(v) for v in vz)])
            print(name, "4Hz h range", round(max(hz) - min(hz), 3),
                  "vz peak", round(max(abs(v) for v in vz), 3))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["estimator", "rate", "table_delta", "return_delta", "static_vz_peak"])
        w.writerows(rows)
    print("csv=", OUT)


if __name__ == "__main__":
    main()
