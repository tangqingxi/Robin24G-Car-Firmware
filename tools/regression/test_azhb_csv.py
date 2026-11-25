#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校验 COM12 的 AZ/HB/ST CSV，并按各自 tick 还原两路数据。"""
import csv
import sys
from pathlib import Path

EXPECTED = 15


def main(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    assert rows, "empty csv"
    for row in rows:
        assert len(row) == EXPECTED, row
    az = [(int(r["tick"]), int(r["seq"]), int(r["value"])) for r in rows if r["kind"] == "AZ"]
    hb = [(int(r["tick"]), int(r["seq"]), int(r["value"])) for r in rows if r["kind"] == "HB"]
    st = [r for r in rows if r["kind"] == "ST"]
    assert len(az) + len(hb) + len(st) == len(rows)
    assert az and hb and st
    assert all(az[i][0] <= az[i + 1][0] for i in range(len(az) - 1)), "AZ tick not monotonic"
    assert all(hb[i][0] <= hb[i + 1][0] for i in range(len(hb) - 1)), "HB tick not monotonic"
    assert all(int(r["tx_drop"]) >= 0 for r in st)
    print(f"PASS azhb csv: AZ={len(az)} HB={len(hb)} ST={len(st)}")
    print(f"AZ first={az[0]} last={az[-1]}")
    print(f"HB first={hb[0]} last={hb[-1]}")
    print(f"ST last={st[-1]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
