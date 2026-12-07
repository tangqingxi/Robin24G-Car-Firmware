#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BHL 串口监视器回归：帧解析、cm 单位、CSV、丢帧和五子图布局。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

os.environ["BARO_BHL_HEADLESS"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from baro_bhl_monitor import (BHL_CSV_FIELDS, BhlPlot, BhlWorker,
                              parse_bhl_line)


class SplitSource:
    def __init__(self):
        self.chunks = [
            b"BHL,1,00001000,1013250,10,11,12,13,1,0\n",
            b"BHL,2,00002000,1013260,20,21,22,23,1,0\n",
            b"noise\n",
            b"BHL,4,00003000,1013270,30,31,32,33,0,2\n",
        ]
        self.i = 0

    def readline(self):
        if self.i < len(self.chunks):
            chunk = self.chunks[self.i]
            self.i += 1
            return chunk
        time.sleep(0.01)
        return b""

    def close(self):
        pass


def test_parse():
    rec = parse_bhl_line(
        "BHL,7,00001000,1013250,10,11,12,13,1,0")
    assert rec["seq"] == 7 and rec["pressure_tick"] == 0x1000
    assert rec["p_01pa"] == 1013250
    assert (rec["hb_cm"], rec["h5_cm"], rec["h10_cm"], rec["h20_cm"]) == (
        10, 11, 12, 13)
    assert rec["valid"] == 1 and rec["tx_drop"] == 0
    assert rec["vz_cm_s"] is None and rec["vz_ch"] is None

    rec2 = parse_bhl_line(
        "BHL,8,00002000,1013260,20,21,22,23,-7,2,1,0")
    assert rec2["vz_cm_s"] == -7 and rec2["vz_ch"] == 2
    assert rec2["valid"] == 1 and rec2["tx_drop"] == 0

    assert parse_bhl_line(
        "BHL,9,00003000,1013260,20,21,22,23,0,3,1,0") is None
    assert parse_bhl_line("BHL,1,2,3") is None
    assert parse_bhl_line("B6,1,2,3") is None


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_bhl_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "bhl.csv"
    worker = BhlWorker(SplitSource(), str(path), queue.Queue(),
                       duration=0.3)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive()
    assert worker.records == 3 and worker.bad == 0
    assert worker.seq_gaps == 1 and worker.seq_lost == 1
    assert worker.last_tx_drop == 2
    with open(path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == BHL_CSV_FIELDS
        rows = list(reader)
    assert [r["seq"] for r in rows] == ["1", "2", "4"]
    assert rows[0]["hb_cm"] == "10" and rows[0]["h20_cm"] == "13"
    assert rows[0]["vz_cm_s"] == "" and rows[0]["vz_ch"] == ""
    assert rows[2]["valid"] == "0" and rows[2]["tx_drop"] == "2"
    assert rows[1]["gap"] == "0" and rows[2]["gap"] == "1"
    assert float(rows[0]["rel_s"]) == 0.0
    path.unlink()
    tmp.rmdir()


def test_plot_layout():
    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.records = 3
            self.seq_gaps = 1
            self.seq_lost = 1
            self.error = ""

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = BhlPlot(w, "unused.csv", window=5.0)
    plot.build()
    for i, line in enumerate((
            "BHL,1,00001000,1013250,10,11,12,13,1,0",
            "BHL,2,00002000,1013260,20,21,22,23,1,0",
            "BHL,4,00003000,1013270,30,31,32,33,0,2",
            "BHL,5,00004000,1013280,40,41,42,43,-9,0,1,0")):
        rec = parse_bhl_line(line)
        rec["rel_s"] = i * 0.5
        w.queue.put(rec)
    plot._refresh()
    assert len(plot.axes) == 6
    assert len(plot.ax_all.lines) == 4
    assert "cm" in plot.ax_all.get_ylabel()
    assert "cm" in plot.ax_h20.get_ylabel()
    assert "cm/s" in plot.ax_vz.get_ylabel()
    assert plot.ax_vz.get_xlabel()
    assert "5 Hz" in plot.ax_vz.get_title()
    _, hb = plot.l_all["hb"].get_data()
    _, h20 = plot.l_all["h20"].get_data()
    assert hb[-1] == 40.0 and h20[-1] == 43.0
    _, sep_h5 = plot.l_sep["h5"].get_data()
    assert sep_h5[-1] == 41.0
    _, vz = plot.l_vz.get_data()
    assert vz[-1] == -9.0
    plot.timer.stop()


def main():
    test_parse()
    test_worker_csv()
    test_plot_layout()
    print("PASS baro bhl monitor: parse 10/12, cm, CSV, gaps, six subplots, single vz")
    return 0


if __name__ == "__main__":
    sys.exit(main())
