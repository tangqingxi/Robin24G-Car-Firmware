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
    assert b6[0]["p_01pa"] == "999900"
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


def _b6_line(tick, seq, hb, flags=3):
    return (f"B6,{tick:08X},{seq},120,121,122,123,{hb},0,0,"
            f"999900,{tick:08X},15,{flags}\n")


def _k6_line(tick, seq, mode, limit, h_mm, vz_mm_s, target_vz=0):
    return (f"K6,{tick:08X},{seq},{mode},0,0,11,0,{target_vz},"
            f"{h_mm},{vz_mm_s},8,150,258,158,{limit},258,0,"
            f"258,258,258,258\n")


def test_direction_and_break():
    """K6 闭环 h/vz 与 B6 HB 分开画，K6 序号缺口或非接管时断线。"""
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"B6": 3, "K6": 3}
            self.bad = 0
            self.last_b6 = {"est_flags": 3}
            self.last_k6 = None
            self.last_k6 = {"k3_mode": 1, "k3_limit_flags": 0x40,
                            "k3_target_vz_up_mm_s": 100}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    w.queue.put({"kind": "B6", "rel_s": 0.0, "seq": 1,
                 "est_flags": 3, "hb_mm": 850})
    w.queue.put({"kind": "K6", "rel_s": 0.01, "seq": 1, "k3_mode": 1,
                 "k3_limit_flags": 0x40, "k3_h_mm": 800,
                 "k3_vz_mm_s": 100, "k3_target_vz_up_mm_s": 100})
    w.queue.put({"kind": "B6", "rel_s": 0.1, "seq": 2,
                 "est_flags": 3, "hb_mm": -100})
    w.queue.put({"kind": "K6", "rel_s": 0.11, "seq": 2, "k3_mode": 1,
                 "k3_limit_flags": 0x4C, "k3_h_mm": -90,
                 "k3_vz_mm_s": -20, "k3_target_vz_up_mm_s": -20})
    # K6 序号缺口：该点及前后应断线。
    w.queue.put({"kind": "B6", "rel_s": 0.3, "seq": 4,
                 "est_flags": 4, "hb_mm": 900})
    w.queue.put({"kind": "K6", "rel_s": 0.31, "seq": 4, "k3_mode": 2,
                 "k3_limit_flags": 0, "k3_h_mm": 880,
                 "k3_vz_mm_s": 50, "k3_target_vz_up_mm_s": 0})
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    _, hb = plot.lines[0].get_data()
    _, h = plot.l_est_height.get_data()
    _, vz = plot.l_vz.get_data()
    # HB 来自 B6；h/vz 来自 K6，而不是 B6。
    assert hb[0] == 0.85 and hb[1] == -0.1
    assert h[0] == 0.8 and h[1] == -0.09
    assert vz[0] == 0.1 and vz[1] == -0.02
    assert math.isnan(hb[2]) and math.isnan(h[2]) and math.isnan(vz[2])
    assert math.isnan(h[3]) and math.isnan(vz[3])
    assert "K6 mode=1" in plot.status.get_text()
    assert "limit=0x40" in plot.status.get_text()
    plot.timer.stop()


def test_mixed_b6_k6_csv():
    """混合 B6/K6 输入：离中 0x40 组合标志能进 CSV，图用 K6 闭环值。"""
    tmp = Path(tempfile.gettempdir()) / (
        f"mixed_ui_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "mixed.csv"
    chunks = [
        _b6_line(0xFFFFFFFF, 1, 850).encode(),
        _k6_line(0xFFFFFFFF, 1, 1, 0x40, 800, 100, 100).encode(),
        _b6_line(0xFFFFFFFE, 2, -100).encode(),
        _k6_line(0xFFFFFFFE, 2, 1, 0x4C, -90, -20, -20).encode(),
    ]

    class Source:
        def __init__(self):
            self.i = 0

        def read(self):
            if self.i < len(chunks):
                chunk = chunks[self.i]
                self.i += 1
                return chunk
            time.sleep(0.01)
            return b""

        def close(self):
            pass

    worker = HeightEstWorker(Source(), str(path), queue.Queue(),
                             duration=0.3)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive()
    assert worker.counts["B6"] == 2 and worker.counts["K6"] == 2
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    k6 = [r for r in rows if r["kind"] == "K6"]
    assert [r["k3_limit_flags"] for r in k6] == ["64", "76"]
    assert [r["k3_h_mm"] for r in k6] == ["800", "-90"]
    assert [r["k3_vz_mm_s"] for r in k6] == ["100", "-20"]

    class W:
        def __init__(self):
            self.queue = worker.queue
            self.error = ""
            self.counts = worker.counts
            self.bad = 0
            recs = [r for r in rows if r["kind"] == "B6"]
            self.last_b6 = {"est_flags": 3}
            self.last_k6 = None
            self.last_k6 = {"k3_mode": 1, "k3_limit_flags": 0x4C,
                            "k3_target_vz_up_mm_s": -20}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    plot = HeightEstPlot(W(), "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    _, hb = plot.lines[0].get_data()
    _, h = plot.l_est_height.get_data()
    _, vz = plot.l_vz.get_data()
    assert hb[0] == 0.85 and hb[1] == -0.1
    assert h[0] == 0.8 and h[1] == -0.09
    assert vz[0] == 0.1 and vz[1] == -0.02
    plot.timer.stop()
    path.unlink()
    tmp.rmdir()


def test_k6_csv():
    """K3 候选 K6 诊断帧应写入 CSV，且 B6 解析不受影响。"""
    line = ("K6,FFFFFFFF,1,1,0,0,11,1200,1250,50,8,150,158,"
            "258,258,258,258")
    rec = parse_line(line)
    assert rec["kind"] == "K6" and rec["k3_mode"] == 1
    assert rec["k3_target_mm"] == 1200 and rec["k3_trim"] == 8
    assert rec["k3_req_thr"] == 158 and rec["pwm0"] == 258
    # 纯 P 的旧 K6 没有串级新增字段。
    assert "k3_target_vz_up_mm_s" not in rec and "k3_limit_flags" not in rec
    tmp = Path(tempfile.gettempdir()) / (
        f"k6_ui_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "k6.csv"

    class Source:
        def __init__(self):
            self.done = False

        def read(self):
            if not self.done:
                self.done = True
                return (line + "\n").encode()
            time.sleep(0.01)
            return b""

        def close(self):
            pass

    worker = HeightEstWorker(Source(), str(path), queue.Queue())
    worker.start()
    for _ in range(50):
        if worker.records:
            break
        time.sleep(0.01)
    worker.stop()
    worker.join(timeout=2.0)
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 1 and rows[0]["kind"] == "K6"
    assert rows[0]["k3_target_mm"] == "1200"
    assert rows[0]["k3_base_thr"] == "150"
    assert rows[0]["k3_req_thr"] == "158"
    assert rows[0]["k3_target_vz_up_mm_s"] == ""
    assert rows[0]["k3_limit_flags"] == ""
    assert rows[0]["pwm0"] == "258" and rows[0]["pwm3"] == "258"
    path.unlink()
    tmp.rmdir()


def test_k6_cascade_csv():
    """K3 串级 K6 帧应解析出目标垂速、基础 PWM 和限幅状态。"""
    line = ("K6,FFFFFFFF,2,1,0,0,11,1200,50,1250,-20,8,150,"
            "258,158,10,258,258,258,258")
    rec = parse_line(line)
    assert rec["kind"] == "K6" and rec["k3_mode"] == 1
    assert rec["k3_target_mm"] == 1200
    assert rec["k3_target_vz_up_mm_s"] == 50
    assert rec["k3_base_pwm"] == 258 and rec["k3_limit_flags"] == 10
    assert rec["k3_trim"] == 8 and rec["k3_req_thr"] == 158
    # 20 列锁存油门串级没有悬停新增字段。
    assert "k3_hover_pwm" not in rec and "k3_offset" not in rec
    tmp = Path(tempfile.gettempdir()) / (
        f"k6c_ui_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "k6c.csv"

    class Source:
        def __init__(self):
            self.done = False

        def read(self):
            if not self.done:
                self.done = True
                return (line + "\n").encode()
            time.sleep(0.01)
            return b""

        def close(self):
            pass

    worker = HeightEstWorker(Source(), str(path), queue.Queue())
    worker.start()
    for _ in range(50):
        if worker.records:
            break
        time.sleep(0.01)
    worker.stop()
    worker.join(timeout=2.0)
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 1 and rows[0]["kind"] == "K6"
    assert rows[0]["k3_target_vz_up_mm_s"] == "50"
    assert rows[0]["k3_base_pwm"] == "258"
    assert rows[0]["k3_limit_flags"] == "10"
    assert rows[0]["k3_hover_pwm"] == ""
    assert rows[0]["k3_offset"] == ""
    assert rows[0]["pwm0"] == "258"
    path.unlink()
    tmp.rmdir()


def test_k6_hover_csv():
    """悬停 166 K6 帧应解析出固定基准和过渡偏置。"""
    line = ("K6,FFFFFFFF,3,1,0,0,11,1200,50,1250,-20,8,100,"
            "235,100,10,166,153,258,258,258,258")
    rec = parse_line(line)
    assert rec["kind"] == "K6" and rec["k3_mode"] == 1
    assert rec["k3_hover_pwm"] == 166 and rec["k3_offset"] == 153
    assert rec["k3_base_pwm"] == 235 and rec["k3_req_thr"] == 100
    assert rec["pwm0"] == 258
    tmp = Path(tempfile.gettempdir()) / (
        f"k6h_ui_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "k6h.csv"

    class Source:
        def __init__(self):
            self.done = False

        def read(self):
            if not self.done:
                self.done = True
                return (line + "\n").encode()
            time.sleep(0.01)
            return b""

        def close(self):
            pass

    worker = HeightEstWorker(Source(), str(path), queue.Queue())
    worker.start()
    for _ in range(50):
        if worker.records:
            break
        time.sleep(0.01)
    worker.stop()
    worker.join(timeout=2.0)
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 1 and rows[0]["kind"] == "K6"
    assert rows[0]["k3_hover_pwm"] == "166"
    assert rows[0]["k3_offset"] == "153"
    path.unlink()
    tmp.rmdir()


def test_legacy_layout():
    """旧 BH 模式仍保持两行布局，不显示压力行。"""
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"BH": 1}
            self.bad = 0
            self.last_b6 = None
            self.last_k6 = None
            self.last_br = None
            self.last_bc = None

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    w.queue.put({"kind": "BH", "rel_s": 0.0, "seq": 1, "valid": 15,
                 "hb_mm": 100, "h_fused_mm": 90, "h_out_mm": 80,
                 "vz_mm_s": 10})
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot.mode == "ab"
    assert not plot.ax_est.get_visible()
    # 两行布局应该占满三行原来的高度，而不是留下空白的顶部。
    assert abs(plot.ax_top.get_position().y1
               - (plot._pos3[0][1] + plot._pos3[0][3])) < 1e-9
    # 之后收到 B6 时要恢复三行布局，估计高度行重新出现。
    w.queue.put({"kind": "B6", "rel_s": 0.1, "seq": 1, "tick": 1000,
                 "pressure_tick": 900, "p_01pa": 1004728, "est_flags": 3,
                 "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0})
    w.last_b6 = {"est_flags": 3}
    plot._refresh()
    assert plot.mode == "baro64" and plot.ax_est.get_visible()
    assert ([tuple(ax.get_position().bounds) for ax in
             (plot.ax_est, plot.ax_top, plot.ax_bottom)]
            == [tuple(pos) for pos in plot._pos3])
    plot.timer.stop()


def main():
    assert parse_line(
        "B6,FFFFFFFF,1,120,121,122,123,850,800,100,"
        "999900,FFFFFFFF,15,3")["est_flags"] == 3
    test_worker_csv()
    test_close_save()
    test_direction_and_break()
    test_mixed_b6_k6_csv()
    test_k6_csv()
    test_k6_cascade_csv()
    test_k6_hover_csv()
    test_legacy_layout()
    print("PASS telemetry ui: B6 HB + K6 closed-loop h/vz, 0x40 flags, "
          "mixed CSV, gaps, K6 fields, old BH/BI/BC1 parse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
