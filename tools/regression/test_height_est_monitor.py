#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""高度估计台架遥测回归：BP/BA/BV/BS/BT 解析、CSV、断线、双图、tick 回绕。"""
import csv
import math
import os
import queue
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from uart_sensor_monitor import (HEIGHT_CSV_FIELDS, HeightEstPlot,
                                 HeightEstWorker, parse_baro_att_line,
                                 parse_baro_bh_line, parse_baro_bi_line,
                                 parse_baro_motor_line,
                                 parse_baro_azsrc_line,
                                 parse_baro_z_line,
                                 parse_baro_pressure_line,
                                 parse_baro_status_line,
                                 parse_baro_timing_line,
                                 parse_baro_vz_line)


class SplitSource:
    def __init__(self):
        self.chunks = [
            b"BP,FFFFFFFF,1,1390000,93000,FFFFFFFF,1013250,-5,-4,255\nBA,",
            b"4294967295,1,32768,0,0,0,1,2,3,1\nnoise\n",
            b"BV,4294967295,1,-100,-5,-20,31\n",
            b"BH,FFFFFFFF,1,-100,90,80,-200,15\n",
            b"BI,FFFFFFFF,1,FFFFFF00,150,0,10,250,15\n",
            b"BM,FFFFFFFF,1,0,120,0,120,65536,-32768,20,15\n",
            b"BZ,FFFFFFFF,1,65536,-32768,10,20,1000,0,0,20,20,7\n",
            b"B3,FFFFFFFF,1,0,120,0,120,-1001,1002,1000,-1001,-1001,20,3\n",
            b"BP,FFFFFFFF,3,1390100,93000,FFFFFFFF,,,,0\n",
            b"BS,4294967295,1,32,1,1,1,1,100,10,0,0,0\n",
            b"BT,4294967295,1,100,200,300,400,500\n",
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
    bp = parse_baro_pressure_line(
        "BP,FFFFFFFF,7,1390000,93000,FFFFFF00,1013250,-5,-4,255")
    assert bp["kind"] == "BP" and bp["tick"] == 0xFFFFFFFF
    assert bp["temp_tick"] == 0xFFFFFF00
    assert bp["fixed_h_mm"] == -5 and bp["rt_h_mm"] == -4
    assert bp["valid"] == 255
    ba = parse_baro_att_line("BA,100,2,32768,0,0,0,1,2,3,1")
    assert ba["qw"] == 32768 and ba["valid"] == 1
    bv = parse_baro_vz_line("BV,100,3,-100,-5,-20,31")
    assert bv["h_mm"] == -5 and bv["vz_mm_s"] == -20
    bh = parse_baro_bh_line("BH,FFFFFFFF,1,-100,90,80,-200,15")
    assert bh["hb_mm"] == -100 and bh["h_fused_mm"] == 90
    assert bh["h_out_mm"] == 80 and bh["vz_mm_s"] == -200
    bi = parse_baro_bi_line(
        "BI,FFFFFFFF,1,FFFFFF00,150,0,10,250,15")
    assert bi["hb_tick"] == 0xFFFFFF00 and bi["v_baro_mm_s"] == 150
    assert bi["residual_mm"] == 10 and bi["dt_baro_ms"] == 250
    bi_new = parse_baro_bi_line(
        "BI,FFFFFFFF,1,FFFFFF00,0,0,10,250,143")
    assert bi_new["valid"] == 0x8F and bi_new["v_baro_mm_s"] == 0
    bm = parse_baro_motor_line(
        "BM,FFFFFFFF,1,0,120,0,120,65536,-32768,20,15")
    assert bm["kind"] == "BM" and bm["pwm1"] == 120 and bm["pwm3"] == 120
    assert bm["az_raw_q16"] == 65536 and bm["az_used_q16"] == -32768
    assert bm["az_n"] == 20 and bm["motor_flags"] == 15
    bz = parse_baro_azsrc_line(
        "BZ,FFFFFFFF,1,65536,-32768,10,20,1000,0,0,20,20,7")
    assert bz["kind"] == "BZ"
    assert bz["az_live_q16"] == 65536 and bz["az_ref_q16"] == -32768
    assert (bz["acc_ax_mg"], bz["acc_ay_mg"], bz["acc_az_mg"]) == (10, 20, 1000)
    assert bz["roll_cdeg"] == 0 and bz["pitch_cdeg"] == 0
    assert bz["az_n"] == 20 and bz["ref_n"] == 20 and bz["az_src_flags"] == 7
    b3 = parse_baro_z_line(
        "B3,FFFFFFFF,1,0,120,0,120,-1001,1002,1000,-1001,-1001,20,3")
    assert b3["kind"] == "B3" and b3["pwm1"] == 120 and b3["pwm3"] == 120
    assert b3["z_raw_mean"] == -1001 and b3["z_pre_mean"] == 1002
    assert b3["z_post_mean"] == 1000 and b3["z_raw_min"] == -1001
    assert b3["z_raw_max"] == -1001 and b3["z_n"] == 20 and b3["z_flags"] == 3
    bs = parse_baro_status_line(
        "BS,100,4,32,1,1,1,1,100,10,0,0,0")
    assert bs["zero_n"] == 32 and bs["zero_ready"] == 1
    bt = parse_baro_timing_line("BT,100,5,100,200,300,400,500")
    assert bt["full_max_us"] == 500
    assert parse_baro_pressure_line("BP,1,2,3") is None
    assert parse_baro_pressure_line(
        "BP,FFFFFFFF,1,1,2,3,4,,,1") is None
    assert parse_baro_att_line("BA,1,2,3") is None
    assert parse_baro_vz_line("BV,1,2,3") is None
    assert parse_baro_status_line("BS,1,2,3") is None
    assert parse_baro_timing_line("BT,1,2,3") is None


def test_tick_wrap_long():
    """模拟 600 s / 4 Hz，24 MHz tick 多次回绕，时间轴仍连续。"""
    from vf_monitor import TickClock

    clock = TickClock()
    tick = 0xFFFFFFFF - 2 * 6000000
    rel = []
    for _ in range(2400):
        tick = (tick + 6000000) & 0xFFFFFFFF
        rel.append(clock.add(tick))
    assert rel[0] == 0.0
    assert 599.0 < rel[-1] < 600.1
    assert all(b >= a for a, b in zip(rel, rel[1:]))
    gaps = [b - a for a, b in zip(rel, rel[1:]) if b - a > 0.30]
    assert not gaps, gaps


def test_worker_csv():
    tmp = Path(tempfile.gettempdir()) / (
        f"height_est_test_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "height.csv"
    worker = HeightEstWorker(SplitSource(), str(path), queue.Queue(),
                             duration=0.4)
    worker.start()
    worker.join(timeout=3.0)
    assert not worker.is_alive()
    assert worker.records == 11, worker.records
    assert worker.bad == 1, worker.bad
    assert worker.counts.get("BP") == 2
    assert worker.counts.get("BH") == 1
    assert worker.counts.get("BI") == 1
    assert worker.counts.get("BM") == 1
    assert worker.counts.get("BZ") == 1
    assert worker.counts.get("B3") == 1
    assert worker.seq_gaps == 1 and worker.seq_lost == 1

    with open(path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        assert reader.fieldnames == HEIGHT_CSV_FIELDS
        rows = list(reader)
    assert {r["kind"] for r in rows} == {
        "BP", "BA", "BV", "BH", "BI", "BM", "BZ", "B3", "BS", "BT"}
    bp1 = [r for r in rows if r["kind"] == "BP"][0]
    assert bp1["raw_pressure"] == "1390000"
    assert bp1["fixed_h_mm"] == "-5" and bp1["rt_h_mm"] == "-4"
    assert bp1["comp_01pa"] == "1013250"
    assert bp1["valid"] == "255"
    bp2 = [r for r in rows if r["kind"] == "BP"][1]
    assert bp2["gap"] == "1" and bp2["valid"] == "0"
    assert bp2["fixed_h_mm"] == "" and bp2["comp_01pa"] == ""
    bh = [r for r in rows if r["kind"] == "BH"][0]
    assert bh["hb_mm"] == "-100" and bh["h_fused_mm"] == "90"
    assert bh["h_out_mm"] == "80" and bh["vz_mm_s"] == "-200"
    bi = [r for r in rows if r["kind"] == "BI"][0]
    assert bi["hb_tick"] == "4294967040"
    assert bi["v_baro_mm_s"] == "150" and bi["residual_mm"] == "10"
    assert bi["dt_baro_ms"] == "250" and bi["ab_flags"] == "15"
    bm = [r for r in rows if r["kind"] == "BM"][0]
    assert bm["pwm1"] == "120" and bm["pwm3"] == "120"
    assert bm["az_raw_q16"] == "65536" and bm["az_used_q16"] == "-32768"
    assert bm["az_n"] == "20" and bm["motor_flags"] == "15"
    bz = [r for r in rows if r["kind"] == "BZ"][0]
    assert bz["az_live_q16"] == "65536" and bz["az_ref_q16"] == "-32768"
    assert bz["acc_az_mg"] == "1000" and bz["roll_cdeg"] == "0"
    assert bz["ref_n"] == "20" and bz["az_src_flags"] == "7"
    b3 = [r for r in rows if r["kind"] == "B3"][0]
    assert b3["pwm1"] == "120" and b3["pwm3"] == "120"
    assert b3["z_raw_mean"] == "-1001" and b3["z_pre_mean"] == "1002"
    assert b3["z_post_mean"] == "1000" and b3["z_raw_min"] == "-1001"
    assert b3["z_raw_max"] == "-1001" and b3["z_n"] == "20"
    assert b3["z_flags"] == "3"
    bs = [r for r in rows if r["kind"] == "BS"][0]
    assert bs["zero_n"] == "32" and bs["zero_ready"] == "1"
    assert bs["tx_drop"] == "0"
    tmp.joinpath("height.csv").unlink()
    tmp.rmdir()


def test_plot_headless():
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"BP": 3, "BV": 2, "BH": 3}
            self.bad = 0
            self.last_status = {"zero_n": 32, "zero_ready": 1,
                                "imu_ready": 1, "bias_ready": 1,
                                "tx_drop": 0, "missed": 0}
            self.last_ab = {"valid": 15}
            self.last_bi = {"valid": 15, "dt_baro_ms": 250}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    w.queue.put({"kind": "BH", "rel_s": 0.0, "seq": 1, "valid": 15,
                 "hb_mm": -100, "h_fused_mm": 90, "h_out_mm": 80,
                 "vz_mm_s": -200})
    w.queue.put({"kind": "BH", "rel_s": 0.25, "seq": 2, "valid": 15,
                 "hb_mm": -200, "h_fused_mm": 100, "h_out_mm": 90,
                 "vz_mm_s": -400})
    w.queue.put({"kind": "BH", "rel_s": 0.50, "seq": 4, "valid": 0,
                 "hb_mm": -300, "h_fused_mm": 110, "h_out_mm": 100,
                 "vz_mm_s": -500})
    w.queue.put({"kind": "BI", "rel_s": 0.0, "seq": 1, "valid": 15,
                 "v_baro_mm_s": 150, "residual_mm": 10, "dt_baro_ms": 250})
    w.queue.put({"kind": "BI", "rel_s": 0.25, "seq": 2, "valid": 15,
                 "v_baro_mm_s": 100, "residual_mm": 20, "dt_baro_ms": 250})
    plot._refresh()
    xs, hb = plot.lines[0].get_data()
    assert len(xs) == 4 and math.isnan(hb[2])
    assert hb[0] == 0.1 and hb[1] == 0.2
    _, fused = plot.lines[1].get_data()
    assert fused[0] == -0.09 and fused[1] == -0.10
    _, hout = plot.lines[2].get_data()
    assert hout[0] == -0.08 and hout[1] == -0.09
    _, vz = plot.l_vz.get_data()
    assert vz[0] == 0.2 and vz[1] == 0.4
    assert not hasattr(plot, "l_vbaro")
    x0, x1 = plot.ax_top.get_xlim()
    assert x0 <= 0.0 and x1 >= 0.5
    plot.timer.stop()


def main():
    test_parse()
    test_tick_wrap_long()
    test_worker_csv()
    test_plot_headless()
    print("PASS height est monitor: BP/BA/BV/BH/BI/BM/BZ/B3/BS/BT, CSV, gaps, "
          "HB/h_fused/h_out, vz only, legacy BI v_baro parse, tick wrap")
    return 0


if __name__ == "__main__":
    sys.exit(main())
