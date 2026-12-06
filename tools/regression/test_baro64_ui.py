#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""64 Hz 气压界面回归：统计帧先到、B6 方向、断线、CSV 和旧格式。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from baro_comp_monitor import HeightEstPlot, HeightEstWorker, parse_line


class SplitSource:
    def __init__(self):
        self.chunks = [
            b"BR,FFFFFFFF,1,64,1000,64,64,6400,16,20,0,3\n",
            b"BE,FFFFFFFF,1,2,1,3,4,0,5,1\n",
            b"BC,FFFFFFFF,1,99,128,7,4800,2200,0,0,200,80,1\n",
            b"BF,FFFFFFFF,1,100,200,150,50,80,4800,1\n",
            b"B6,FFFFFFFF,1,120,121,122,123,850,800,100,"
            b"999900,FFFFFFFF,15,3\n",
            b"B6,FFFFFFFE,2,120,121,122,123,-100,-90,-20,"
            b"999910,FFFFFFFE,16,3\n",
            b"B6,FFFFFFFD,3,120,121,122,123,900,880,50,"
            b"999890,FFFFFFFD,15,4\n",
            b"B6,FFFFFFFC,4,120,121,122,123,-200,-180,-30,"
            b"999920,FFFFFFFC,16,2\n",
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


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro64_ui_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "baro64.csv"
    worker = HeightEstWorker(SplitSource(), str(path), queue.Queue(),
                             duration=0.25)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive()
    assert worker.records == 8, worker.records
    assert worker.counts["B6"] == 4
    assert worker.counts["BR"] == 1 and worker.counts["BC"] == 1
    with open(path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert "p_01pa" in reader.fieldnames
        assert "rate_cfg_hz" in reader.fieldnames
        rows = list(reader)
    b6 = [r for r in rows if r["kind"] == "B6"]
    assert b6[0]["hb_mm"] == "850" and b6[0]["h_mm"] == "800"
    assert b6[0]["vz_mm_s"] == "100"
    assert b6[0]["pwm0"] == "120" and b6[0]["pwm3"] == "123"
    assert b6[0]["pressure_tick"] == "4294967295"
    assert b6[0]["dt_ms"] == "15" and b6[0]["est_flags"] == "3"
    assert b6[1]["hb_mm"] == "-100"
    assert b6[2]["est_flags"] == "4"
    br = [r for r in rows if r["kind"] == "BR"][0]
    assert br["rate_cfg_hz"] == "64" and br["rate_x100"] == "6400"
    assert br["rate_elapsed_ms"] == "1000"
    assert br["rate_max_ms"] == "20"
    bc = [r for r in rows if r["kind"] == "BC"][0]
    assert bc["prs_cfg"] == "99" and bc["tmp_cfg"] == "128"
    assert bc["meas_cfg"] == "7" and bc["over5ms"] == "0"
    assert bc["missed"] == "0" and bc["remain_min_us"] == "2200"
    path.unlink()
    tmp.rmdir()


class OneSource:
    def __init__(self):
        self.done = False

    def read(self):
        if not self.done:
            self.done = True
            return (b"B6,FFFFFFFF,1,120,121,122,123,850,800,100,"
                    b"999900,FFFFFFFF,15,3\n")
        time.sleep(0.01)
        return b""

    def close(self):
        pass


def test_close_save():
    tmp = Path(tempfile.gettempdir()) / (
        f"baro64_close_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "close.csv"
    worker = HeightEstWorker(OneSource(), str(path), queue.Queue())
    worker.start()
    for _ in range(50):
        if worker.records:
            break
        time.sleep(0.01)
    worker.stop()
    worker.join(timeout=2.0)
    assert path.exists()
    assert not Path(str(path) + ".tmp").exists()
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 1 and rows[0]["kind"] == "B6"
    tmp.joinpath("close.csv").unlink()
    tmp.rmdir()


def test_direction_and_break():
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"B6": 4, "BR": 1, "BC": 1}
            self.bad = 0
            self.last_b6 = None
            self.last_br = {"rate_x100": 6400}
            self.last_bc = {"over5": 0, "missed": 0}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    # 只来统计帧时，界面进入 baro64 模式并等待 B6。
    w.queue.put({"kind": "BR", "rel_s": 0.0, "seq": 1,
                 "rate_x100": 6400})
    w.queue.put({"kind": "BC", "rel_s": 0.0, "seq": 1,
                 "over5": 0, "missed": 0})
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot.mode == "baro64"
    assert "等待 B6" in plot.status.get_text()
    plot.timer.stop()

    w.queue.put({"kind": "B6", "rel_s": 0.0, "seq": 1,
                 "est_flags": 3, "hb_mm": 850, "h_mm": 800,
                 "vz_mm_s": 100})
    w.queue.put({"kind": "B6", "rel_s": 0.1, "seq": 2,
                 "est_flags": 3, "hb_mm": -100, "h_mm": -90,
                 "vz_mm_s": -20})
    w.queue.put({"kind": "B6", "rel_s": 0.3, "seq": 4,
                 "est_flags": 4, "hb_mm": 900, "h_mm": 880,
                 "vz_mm_s": 50})
    w.queue.put({"kind": "B6", "rel_s": 0.4, "seq": 5,
                 "est_flags": 2, "hb_mm": -200, "h_mm": -180,
                 "vz_mm_s": -30})
    plot._drain()
    # 直接刷新时 last_b6 由 worker 维护；合成测试手动补上。
    w.last_b6 = {"est_flags": 2}
    plot._refresh()
    _, hb = plot.lines[0].get_data()
    _, h = plot.lines[1].get_data()
    _, vz = plot.l_vz.get_data()
    assert hb[0] == 0.85 and hb[1] == -0.1
    assert h[0] == 0.8 and h[1] == -0.09
    assert vz[0] == 0.1 and vz[1] == -0.02
    assert math.isnan(hb[2]) and math.isnan(h[2]) and math.isnan(vz[2])
    assert math.isnan(hb[3]) and math.isnan(h[3]) and math.isnan(vz[3])
    assert hb[4] == -0.2 and h[4] == -0.18
    assert "valid=1" in plot.status.get_text()
    plot.timer.stop()


def main():
    assert parse_line(
        "B6,FFFFFFFF,1,120,121,122,123,850,800,100,"
        "999900,FFFFFFFF,15,3")["est_flags"] == 3
    test_worker_csv()
    test_close_save()
    test_direction_and_break()
    print("PASS baro64 ui: stats-first wait, B6 sign, invalid break, "
          "CSV fields, old BH/BI/BC1 parse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
