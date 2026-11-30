#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三阶互补：1 Hz 真实升降段核对。"""
import csv
import sys
from pathlib import Path

ROOT = Path(r"E:\泡沫纸飞机\code")
sys.path.insert(0, str(ROOT / "tools" / "regression"))
import three_stage_complementary_replay as m  # noqa: E402

OUT = ROOT / "data" / "logs" / "three_stage_real_metrics.csv"


def avg(e, a, b):
    z = [x[1] for x in e if a <= x[0] <= b]
    return sum(z) / len(z)


def main():
    az, hb = m.base.load_azhb(ROOT / "data/logs/azhb_20261126_130906.csv")
    az = [x for x in az if 40 <= x[0] <= 90]
    hb = [x for x in hb if 40 <= x[0] <= 90]
    h0 = hb[0][1]
    rows = []
    for name, kh, kv, kb in (("slow", .1, .5, .002),
                             ("mid", .2, 1, .01),
                             ("fast", .3, 2, .03)):
        e, sat, ratel = m.three_stage(az, hb, h0, kh, kv, kb, 4, .5)
        g = avg(e, 46, 53)
        tab = avg(e, 57, 68) - g
        ret = avg(e, 75, 90) - g
        rows.append([name, tab, ret, e[-1][3], sat, ratel])
        print(name, "table", round(tab, 3), "return", round(ret, 3))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["gain_set", "table_delta", "return_delta", "b_end",
                    "b_sat", "b_rate"])
        w.writerows(rows)
    print("csv=", OUT)


if __name__ == "__main__":
    main()
