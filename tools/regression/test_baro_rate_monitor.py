#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""气压采样率/时序诊断 CSV 解析回归。

帧内速率单位 Hz，耗时/剩余预算单位 µs，采样间隔和抖动单位 ms，
高度单位 mm，垂速单位 mm/s。覆盖 BR/BE/BC/BF/B6 五类帧的字段解析
和统一 CSV 输出。
"""
import csv
import os
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from baro_rate_monitor import (CSV_FIELDS, RateCsv, parse_control_line,
                               parse_error_line, parse_est_line,
                               parse_phase_line, parse_rate_line)


def test_parse():
    br = parse_rate_line("BR,FFFFFFFF,1,8,1000,8,8,800,126,125,0,3")
    assert br["kind"] == "BR" and br["cfg_hz"] == 8
    assert br["rate_x100"] == 800 and br["median_ms"] == 126
    be = parse_error_line("BE,FFFFFFFF,1,2,1,3,4,0,5,1")
    assert be["notready"] == 2 and be["defer"] == 3
    bc = parse_control_line(
        "BC,FFFFFFFF,1,35,128,7,5100,2100,2,1,300,80,1")
    assert bc["prs_cfg"] == 35 and bc["tmp_cfg"] == 128
    assert bc["full_max_us"] == 5100 and bc["over5"] == 2
    bf = parse_phase_line("BF,FFFFFFFF,1,100,200,150,50,80,5100,1")
    assert bf["ready_us"] == 100 and bf["press_us"] == 200
    assert bf["comp_us"] == 50
    b6 = parse_est_line(
        "B6,FFFFFFFF,1,120,120,120,120,850,800,10,999900,FFFFFFFF,15,3")
    assert b6["hb_mm"] == 850 and b6["h_mm"] == 800
    assert b6["vz_mm_s"] == 10 and b6["pressure_tick"] == 0xFFFFFFFF
    assert b6["est_flags"] == 3


def test_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_rate_test_{os.getpid()}_{time.time_ns()}.csv")
    out = RateCsv(tmp)
    out.write(parse_rate_line(
        "BR,FFFFFFFF,1,8,1000,8,8,800,126,125,0,3"))
    out.write(parse_error_line("BE,FFFFFFFF,1,2,1,3,4,0,5,1"))
    out.write(parse_control_line(
        "BC,FFFFFFFF,1,35,128,7,5100,2100,2,1,300,80,1"))
    out.write(parse_phase_line(
        "BF,FFFFFFFF,1,100,200,150,50,80,5100,1"))
    out.write(parse_est_line(
        "B6,FFFFFFFF,1,120,120,120,120,850,800,10,999900,FFFFFFFF,15,3"))
    out.close()
    with open(tmp, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == CSV_FIELDS
        rows = list(reader)
    assert {r["kind"] for r in rows} == {"BR", "BE", "BC", "BF", "B6"}
    br = [r for r in rows if r["kind"] == "BR"][0]
    assert br["cfg_hz"] == "8" and br["rate_x100"] == "800"
    bc = [r for r in rows if r["kind"] == "BC"][0]
    assert bc["full_max_us"] == "5100" and bc["over5"] == "2"
    b6 = [r for r in rows if r["kind"] == "B6"][0]
    assert b6["hb_mm"] == "850" and b6["h_mm"] == "800"
    assert b6["vz_mm_s"] == "10" and b6["pressure_tick"] == "4294967295"
    tmp.unlink()


def main():
    test_parse()
    test_csv()
    print("PASS baro rate monitor: BR/BE/BC/BF/B6 parse, CSV, summary fields")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
