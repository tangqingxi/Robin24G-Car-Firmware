#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""64 Hz 电机诊断上位机回归：PM/MK 解析、压力单位、PWM 对齐和 CSV。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from baro_comp_monitor import (HEIGHT_CSV_FIELDS, HeightEstPlot,
                               HeightEstWorker, parse_line)


class SplitSource:
    def __init__(self):
        self.chunks = [
            b"PM,00001000,7,1013250,00001180,120,121,122,123,"
            b"850,800,100,16,0,19\n",
            b"MK,00002000,1\n",
            b"PM,00003000,8,1013260,00003180,130,131,132,133,"
            b"860,810,110,8,1,3\n",
        ]
        self.i = 0

    def read(self):
        if self.i < len(self.chunks):
            chunk = self.chunks[self.i]
            self.i += 1
            return chunk
        time.sleep(0.01)
        return b""

    def close(self):
        pass


def test_parse():
    rec = parse_line(
        "PM,00001000,7,1013250,00001180,120,121,122,123,"
        "850,800,100,16,0,19")
    assert rec["kind"] == "PM"
    assert rec["tick"] == 0x1000 and rec["seq"] == 7
    assert rec["pressure_tick"] == 0x1000 and rec["p_01pa"] == 1013250
    assert rec["pm_ctrl_tick"] == 0x1180
    assert [rec[f"pwm{i}"] for i in range(4)] == [120, 121, 122, 123]
    assert rec["hb_mm"] == 850 and rec["h_mm"] == 800
    assert rec["vz_mm_s"] == 100
    assert rec["pm_age_us"] == 16 and rec["pm_drop"] == 0
    assert rec["est_flags"] == 3 and rec["pm_armed"] == 1
    mk = parse_line("MK,00002000,1")
    assert mk == {"kind": "MK", "tick": 0x2000, "seq": 1}
    assert parse_line("PM,1,2,3") is None
    assert parse_line("PM,1000,1,1013250,1180,120,121,122") is None
    assert parse_line("MK,1000") is None


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_motor_diag_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "motor.csv"
    worker = HeightEstWorker(SplitSource(), str(path), queue.Queue(),
                             duration=0.3)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive()
    assert worker.counts.get("PM") == 2 and worker.counts.get("MK") == 1
    with open(path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == HEIGHT_CSV_FIELDS
        rows = list(reader)
    pm = [r for r in rows if r["kind"] == "PM"]
    mk = [r for r in rows if r["kind"] == "MK"]
    assert len(pm) == 2 and len(mk) == 1
    assert pm[0]["tick"] == str(0x1000)
    assert pm[0]["pressure_tick"] == str(0x1000)
    assert pm[0]["seq"] == "7"
    assert pm[0]["p_01pa"] == "1013250"
    assert [pm[0][f"pwm{i}"] for i in range(4)] == ["120", "121", "122", "123"]
    assert pm[0]["hb_mm"] == "850" and pm[0]["h_mm"] == "800"
    assert pm[0]["vz_mm_s"] == "100"
    assert pm[0]["pm_ctrl_tick"] == str(0x1180)
    assert pm[0]["pm_age_us"] == "16" and pm[0]["pm_drop"] == "0"
    assert pm[0]["est_flags"] == "3" and pm[0]["pm_armed"] == "1"
    assert pm[1]["pm_drop"] == "1" and pm[1]["pm_armed"] == "0"
    assert mk[0]["tick"] == str(0x2000)
    path.unlink()
    tmp.rmdir()


def test_plot_headless():
    os.environ["BARO_COMP_HEADLESS"] = "1"
    from baro_comp_monitor import HeightEstPlot

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"PM": 2, "MK": 1}
            self.last_pm = None
            self.last_br = None
            self.last_bc = None
            self.last_b6 = None

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = HeightEstPlot(w, "unused.csv", window=3.0)
    plot.build()
    for rel_s, line in (
            (0.0, "PM,00001000,7,1013250,00001180,120,121,122,123,"
                  "850,800,100,16,0,19"),
            (0.5, "MK,00002000,1")):
        rec = parse_line(line)
        rec["rel_s"] = rel_s
        w.queue.put(rec)
        if rec["kind"] == "PM":
            w.last_pm = rec
    plot._refresh()
    assert plot.ax_pwm.get_visible()
    xs, ys = plot.l_pressure.get_data()
    assert xs and abs(ys[-1] - 101325.0) < 1e-6
    _, pwm0 = plot.l_pwm[0].get_data()
    assert pwm0[-1] == 120.0
    _, hb = plot.lines[0].get_data()
    assert hb[-1] == 0.85
    assert len(plot.marker_lines) == 3
    plot.timer.stop()


def main():
    test_parse()
    test_worker_csv()
    test_plot_headless()
    print("PASS baro motor diag monitor: PM/MK parse, 0.1 Pa, "
          "PWM align, CSV, markers")
    return 0


if __name__ == "__main__":
    sys.exit(main())
