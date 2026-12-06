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


def test_pressure_plot():
    """B6 压力曲线：Pa 换算、置零前显示、缺值/缺帧/过期断线、共用时间轴。"""
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"B6": 6}
            self.bad = 0
            self.last_b6 = {"est_flags": 3}
            self.last_br = {"rate_x100": 6400}
            self.last_bc = {"over5": 0, "missed": 0}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    base = 1000000
    recs = [
        # 置零前 flags=0 也要显示压力。
        {"kind": "B6", "rel_s": 0.0, "seq": 1, "tick": base,
         "pressure_tick": base - 1000, "p_01pa": 1004728,
         "est_flags": 0, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
        {"kind": "B6", "rel_s": 0.1, "seq": 2, "tick": base + 240000,
         "pressure_tick": base + 230000, "p_01pa": 1004730,
         "est_flags": 0, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
        # 缺压力值。
        {"kind": "B6", "rel_s": 0.2, "seq": 3, "tick": base + 480000,
         "pressure_tick": base + 470000, "p_01pa": None,
         "est_flags": 0, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
        # 缺帧且带过期标志。
        {"kind": "B6", "rel_s": 0.3, "seq": 5, "tick": base + 720000,
         "pressure_tick": base + 710000, "p_01pa": 1004740,
         "est_flags": 4, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
        # 压力样本超过 2500 ms 未更新。
        {"kind": "B6", "rel_s": 0.4, "seq": 6, "tick": base + 960000,
         "pressure_tick": base + 960000 - 61000000, "p_01pa": 1004750,
         "est_flags": 3, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
        {"kind": "B6", "rel_s": 0.5, "seq": 7, "tick": base + 1200000,
         "pressure_tick": base + 1200000 - 1000, "p_01pa": 1004760,
         "est_flags": 3, "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0},
    ]
    for rec in recs:
        w.queue.put(rec)
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    _, pressure = plot.l_pressure.get_data()
    assert pressure[0] == 100472.8
    assert pressure[1] == 100473.0
    assert math.isnan(pressure[2])          # 缺值断线
    assert math.isnan(pressure[3])          # 缺帧断线
    assert math.isnan(pressure[4])          # 过期标志断线
    assert math.isnan(pressure[5])          # 压力样本过期断线
    assert pressure[6] == 100476.0
    # 三张图横向数据完全对齐。
    assert list(plot.l_pressure.get_xdata()) == list(
        plot.lines[0].get_xdata())
    assert plot.ax_pressure.get_xlim() == plot.ax_top.get_xlim()
    assert plot.ax_top.get_xlim() == plot.ax_bottom.get_xlim()
    # 纵轴自动缩放到绝对压力，刻度不使用 1e5 偏移。
    y0, y1 = plot.ax_pressure.get_ylim()
    assert y0 > 100000 and y1 > y0
    assert plot.ax_pressure.yaxis.get_major_formatter().get_useOffset() is False
    plot.timer.stop()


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
    assert not plot.ax_pressure.get_visible()
    # 两行布局应该占满三行原来的高度，而不是留下空白的顶部。
    assert abs(plot.ax_top.get_position().y1
               - (plot._pos3[0][1] + plot._pos3[0][3])) < 1e-9
    # 之后收到 B6 时要恢复三行布局，压力行重新出现。
    w.queue.put({"kind": "B6", "rel_s": 0.1, "seq": 1, "tick": 1000,
                 "pressure_tick": 900, "p_01pa": 1004728, "est_flags": 3,
                 "hb_mm": 0, "h_mm": 0, "vz_mm_s": 0})
    w.last_b6 = {"est_flags": 3}
    plot._refresh()
    assert plot.mode == "baro64" and plot.ax_pressure.get_visible()
    assert ([tuple(ax.get_position().bounds) for ax in
             (plot.ax_pressure, plot.ax_top, plot.ax_bottom)]
            == [tuple(pos) for pos in plot._pos3])
    plot.timer.stop()


def main():
    assert parse_line(
        "B6,FFFFFFFF,1,120,121,122,123,850,800,100,"
        "999900,FFFFFFFF,15,3")["est_flags"] == 3
    test_worker_csv()
    test_close_save()
    test_direction_and_break()
    test_pressure_plot()
    test_k6_csv()
    test_k6_cascade_csv()
    test_k6_hover_csv()
    test_legacy_layout()
    print("PASS baro64 ui: stats-first wait, B6 sign, invalid break, "
          "pressure Pa/break/axis, K6 fields, CSV fields, old BH/BI/BC1 parse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
