#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用固件格式化输出验证 HBV/VF 的 17 列和字段值。"""
import csv
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from vf_monitor import parse_line


def main():
    if len(sys.argv) > 1:
        text = subprocess.run([sys.argv[1]], check=True, text=True,
                              capture_output=True).stdout
        rows = list(csv.reader(text.splitlines()))
    else:
        rows = list(csv.reader(open(r"E:\tmp\vf_format.csv", encoding="utf-16")))
    assert len(rows) == 3
    assert len(rows[0]) == 17 and rows[0][0] == "kind"
    assert len(rows[1]) == 17 and rows[1][0] == "HBV"
    assert len(rows[2]) == 17 and rows[2][0] == "VF"
    hb = parse_line(",".join(rows[1]))
    vf = parse_line(",".join(rows[2]))
    assert hb and vf
    assert hb["tick"] == 0xFFFFFFFF and hb["seq"] == 0xFFFFFFFF
    assert hb["valid"] == 1 and hb["raw_pressure"] == -2147483647
    assert vf["valid"] == 1 and vf["h_m"] == 100 / 65536
    assert max(len(",".join(r).encode()) for r in rows[1:]) <= 159
    print("PASS vf log format: 17 columns, max frame, Python parse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
