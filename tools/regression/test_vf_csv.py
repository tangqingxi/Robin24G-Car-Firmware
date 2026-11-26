#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""高度漂移 CSV 解析/时间轴/断点回归。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from vf_monitor import parse_line, TickClock


def main():
    a = "VF,4294963200,0,0,100,200,300,400,1,1,0,0,0,0,0,0,0"
    b = "HBV,4096,7,-700,-3000,2000,500,400,1,1,123456,1000,100000,4095,3,2,1"
    ra = parse_line(a)
    rb = parse_line(b)
    assert ra and rb
    assert ra["h_m"] == 100 / 65536
    assert rb["hb_m"] == -0.7
    assert parse_line("HBV,1,2") is None
    assert parse_line("kind,tick") is None
    c = TickClock()
    x = c.add(4294963200)
    y = c.add(4096)
    assert x == 0.0 and y > 0.0 and y < 1.0
    print("PASS vf csv: parse, wrap, gaps")
    return 0


if __name__ == "__main__":
    sys.exit(main())
