#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""原始气压 BR1 上位机回归：解析、串口分包、tick 回绕、CSV 与断线。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from uart_sensor_monitor import (BARO_RAW_CSV_FIELDS, BaroRawWorker,
                                 baro_is_gap, baro_raw_plot_series,
                                 parse_baro_raw_line)


class SplitSource:
    """把 BR1 流故意拆成多块，并在中间插入噪声。"""

    def __init__(self):
        self.chunks = [
            b"BR1,4294963200,1,-5\nBR1,",
            b"20,2,0\nnoise\n",
            b"BR1,7000000,4,123\n",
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
    a = parse_baro_raw_line("BR1,4294963200,7,-12345")
    assert a == {"tick": 4294963200, "seq": 7, "raw_pressure": -12345}, a
    assert parse_baro_raw_line("BR1,0,0,0")["raw_pressure"] == 0
    assert parse_baro_raw_line("BR1,1,2") is None
    assert parse_baro_raw_line("br1,1,2,3") is None
    assert parse_baro_raw_line("BR1,-1,2,3") is None
    assert parse_baro_raw_line("BR1,4294967296,2,3") is None
    assert parse_baro_raw_line("BR1,1,2,3.5") is None
    assert parse_baro_raw_line("") is None


def test_series_gap():
    records = [
        {"rel_s": 0.0, "seq": 1, "raw_pressure": -5},
        {"rel_s": 0.25, "seq": 2, "raw_pressure": 0},
        {"rel_s": 0.50, "seq": 4, "raw_pressure": 123},
        {"rel_s": 2.00, "seq": 5, "raw_pressure": 7},
    ]
    assert not baro_is_gap(records[0], records[1])
    assert baro_is_gap(records[1], records[2])
    assert baro_is_gap(records[2], records[3])
    xs, ys = baro_raw_plot_series(records)
    assert xs == [0.0, 0.25, 0.50, 0.50, 2.00, 2.00], xs
    assert ys[0] == -5 and ys[1] == 0 and ys[3] == 123 and ys[5] == 7, ys
    assert ys[2] != ys[2] and ys[4] != ys[4], ys   # NaN = 断线
    # 只画实际样本，没有插值点
    assert len([v for v in ys if v == v]) == len(records)


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_raw_test_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    csv_path = tmp / "raw.csv"
    worker = BaroRawWorker(SplitSource(), str(csv_path), queue.Queue(),
                           duration=0.4)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive(), "worker 未按时结束"
    assert worker.records == 3, worker.records
    assert worker.bad == 1, worker.bad          # 噪声行
    assert worker.seq_gaps == 1 and worker.seq_lost == 1

    with open(csv_path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == BARO_RAW_CSV_FIELDS, reader.fieldnames
        rows = list(reader)
    assert len(rows) == 3
    assert [r["seq"] for r in rows] == ["1", "2", "4"]
    assert [r["raw_pressure"] for r in rows] == ["-5", "0", "123"]
    assert [r["gap"] for r in rows] == ["0", "0", "1"]
    assert rows[0]["rel_s"] == "0.0"
    assert 0 < float(rows[1]["rel_s"]) < 0.01       # 32 位 tick 回绕后仍连续
    assert 0.28 < float(rows[2]["rel_s"]) < 0.31
    for row in rows:
        assert row["raw_pressure"].lstrip("-").isdigit()
    tmp.joinpath("raw.csv").unlink()
    tmp.rmdir()


def test_plot_headless():
    """无窗口检查单曲线：断点 NaN、x 轴为板端相对秒数、滚动窗口。"""
    os.environ["BARO_RAW_HEADLESS"] = "1"
    from uart_sensor_monitor import BaroRawPlot

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.seq_gaps = 1
            self.seq_lost = 1
            self.bad = 0

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = BaroRawPlot(w, "unused.csv", window=3.0)
    plot.build()
    for rec in (
            {"rel_s": 0.0, "seq": 1, "raw_pressure": -5},
            {"rel_s": 0.25, "seq": 2, "raw_pressure": 0},
            {"rel_s": 0.50, "seq": 4, "raw_pressure": 123},
            {"rel_s": 2.00, "seq": 5, "raw_pressure": 7}):
        w.queue.put(rec)
    plot._refresh()
    xs, ys = plot.line.get_data()
    assert len(xs) == 6 and len(ys) == 6, (xs, ys)
    assert sum(1 for v in ys if math.isnan(v)) == 2
    assert list(xs) == [0.0, 0.25, 0.50, 0.50, 2.00, 2.00], xs
    x0, x1 = plot.ax.get_xlim()
    assert x0 <= 0.0 and x1 >= 2.0
    plot.timer.stop()


def main():
    test_parse()
    test_series_gap()
    test_worker_csv()
    test_plot_headless()
    print("PASS baro raw monitor: parse, split packets, tick wrap, CSV, gaps, plot")
    return 0


if __name__ == "__main__":
    sys.exit(main())
