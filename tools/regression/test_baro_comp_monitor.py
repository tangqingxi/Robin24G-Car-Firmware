#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""原始压力/定点温补 BC1 上位机回归：解析、分包、CSV、断线与双图。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from uart_sensor_monitor import (BARO_COMP_CSV_FIELDS, BaroCompWorker,
                                 baro_comp_plot_series,
                                 parse_baro_comp_line)


class SplitSource:
    """把 BC1 流故意拆成多块，并在中间插入噪声。"""

    def __init__(self):
        self.chunks = [
            b"BC1,4294963200,1,1340000,93000,4294963200,1013250,1\nBC1,",
            b"20,2,1340100,93000,4294963200,,0\nnoise\n",
            b"BC1,7000000,4,1340200,93100,7000000,1013260,1\n",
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
    a = parse_baro_comp_line(
        "BC1,4294963200,7,1340000,93000,4294963200,1013250,1")
    assert a == {"tick": 4294963200, "seq": 7, "raw_pressure": 1340000,
                 "temp_raw": 93000, "temp_tick": 4294963200,
                 "comp_01pa": 1013250, "valid": 1}, a
    b = parse_baro_comp_line("BC1,100,8,-12345,,,,0")
    assert b["temp_raw"] is None and b["temp_tick"] is None
    assert b["comp_01pa"] is None and b["valid"] == 0
    c = parse_baro_comp_line("BC1,100,9,0,93000,90,,0")
    assert c["temp_raw"] == 93000 and c["comp_01pa"] is None
    assert parse_baro_comp_line("BC1,1,2,3") is None
    assert parse_baro_comp_line("BC2,1,2,3,4,5,6,1") is None
    assert parse_baro_comp_line("BC1,1,2,3,4,5,,1") is None       # 有效但无 comp
    assert parse_baro_comp_line("BC1,1,2,3,4,5,6,0") is None     # 无效却有 comp
    assert parse_baro_comp_line("BC1,1,2,3,4,,,0") is None       # 温度缺 tick
    assert parse_baro_comp_line("BC1,-1,2,3,,,,0") is None
    assert parse_baro_comp_line("") is None


def _rec(rel, seq, raw, valid, comp=None, temp=93000, temp_tick=0):
    return {"rel_s": rel, "seq": seq, "raw_pressure": raw,
            "temp_raw": temp, "temp_tick": temp_tick,
            "comp_01pa": comp, "valid": valid}


def test_series():
    records = [
        _rec(0.0, 1, 100, 1, 1013250),
        _rec(0.25, 2, 110, 1, 1013260),
        _rec(0.50, 4, 120, 0, None),          # 序号缺口，且温补无效
        _rec(2.00, 5, 130, 1, 1013280),       # 时间缺口
        _rec(2.25, 6, 140, 1, 1013290),
    ]
    xs, raw_ys, comp_ys = baro_comp_plot_series(records)
    assert xs == [0.0, 0.25, 0.50, 0.50, 2.00, 2.00, 2.25], xs
    assert raw_ys[0] == 100 and raw_ys[1] == 110 and raw_ys[3] == 120
    assert math.isnan(raw_ys[2]) and math.isnan(raw_ys[4])
    assert comp_ys[0] == 101325.0 and comp_ys[1] == 101326.0
    assert math.isnan(comp_ys[2]) and math.isnan(comp_ys[3])
    assert math.isnan(comp_ys[4])
    assert comp_ys[5] == 101328.0 and comp_ys[6] == 101329.0
    # 没有平滑/插值：每个有效点都严格等于 comp_01pa / 10
    for rec, y in zip(
            [r for r in records if r["valid"] == 1],
            [101325.0, 101326.0, 101328.0, 101329.0]):
        assert rec["comp_01pa"] / 10.0 == y


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_comp_test_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    csv_path = tmp / "comp.csv"
    worker = BaroCompWorker(SplitSource(), str(csv_path), queue.Queue(),
                            duration=0.4)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive(), "worker 未按时结束"
    assert worker.records == 3, worker.records
    assert worker.bad == 1, worker.bad
    assert worker.valid_count == 2 and worker.invalid_count == 1
    assert worker.seq_gaps == 1 and worker.seq_lost == 1

    with open(csv_path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == BARO_COMP_CSV_FIELDS, reader.fieldnames
        rows = list(reader)
    assert len(rows) == 3
    assert [r["seq"] for r in rows] == ["1", "2", "4"]
    assert [r["raw_pressure"] for r in rows] == ["1340000", "1340100", "1340200"]
    assert [r["temp_raw"] for r in rows] == ["93000", "93000", "93100"]
    assert [r["comp_01pa"] for r in rows] == ["1013250", "", "1013260"]
    assert [r["valid"] for r in rows] == ["1", "0", "1"]
    assert [r["gap"] for r in rows] == ["0", "0", "1"]
    assert rows[0]["rel_s"] == "0.0"
    assert 0 < float(rows[1]["rel_s"]) < 0.01       # 32 位 tick 回绕后仍连续
    assert 0.28 < float(rows[2]["rel_s"]) < 0.31
    tmp.joinpath("comp.csv").unlink()
    tmp.rmdir()


def test_plot_headless():
    os.environ["BARO_COMP_HEADLESS"] = "1"
    from uart_sensor_monitor import BaroCompPlot

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.valid_count = 4
            self.invalid_count = 1
            self.seq_gaps = 1
            self.seq_lost = 1
            self.bad = 0

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = BaroCompPlot(w, "unused.csv", window=3.0)
    plot.build()
    for rec in (
            _rec(0.0, 1, 100, 1, 1013250),
            _rec(0.25, 2, 110, 1, 1013260),
            _rec(0.50, 4, 120, 0, None),
            _rec(2.00, 5, 130, 1, 1013280)):
        w.queue.put(rec)
    plot._refresh()
    xs, raw_ys = plot.raw_line.get_data()
    _, comp_ys = plot.comp_line.get_data()
    assert len(xs) == 6 and len(raw_ys) == 6 and len(comp_ys) == 6
    assert sum(1 for v in raw_ys if math.isnan(v)) == 2       # 两个缺口
    assert sum(1 for v in comp_ys if math.isnan(v)) == 3      # 两个缺口 + 温补无效
    assert comp_ys[0] == 101325.0 and comp_ys[1] == 101326.0
    assert comp_ys[5] == 101328.0
    x0, x1 = plot.ax_raw.get_xlim()
    assert x0 <= 0.0 and x1 >= 2.0
    assert plot.ax_raw.get_xlim() == plot.ax_comp.get_xlim()
    plot.timer.stop()


def main():
    test_parse()
    test_series()
    test_worker_csv()
    test_plot_headless()
    print("PASS baro comp monitor: parse, split packets, CSV, gaps, "
          "invalid comp blank, two plots")
    return 0


if __name__ == "__main__":
    sys.exit(main())
