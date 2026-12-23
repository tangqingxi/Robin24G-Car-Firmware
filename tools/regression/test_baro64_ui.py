#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""64 Hz 气压界面回归：统计帧先到、B6 方向、断线、CSV 和旧格式。

帧内单位：高度 mm，垂速 mm/s，压力 0.1 Pa，PWM 为原始占空比计数，
时间 rel_s 为秒、dt_ms 为毫秒、age_us 为微秒。界面把压力除以 10
显示为 Pa，垂直速度除以 1000 显示为 m/s。
"""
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


# 混合帧经工作线程写入 CSV：验证记录数、帧计数、字段和原始单位保留。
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


# 停止后必须把缓存原子落盘为最终 CSV，且不残留 .tmp 文件。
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


def _pm_line(tick, seq, pressure, ctrl_tick, pwm, hb, h, vz, age,
             drop, flags, raw_temp=None, temp_tick=None):
    fields = ["PM", f"{tick:08X}", str(seq), str(pressure),
              f"{ctrl_tick:08X}"] + [str(x) for x in pwm] + [
                  str(hb), str(h), str(vz), str(age), str(drop), str(flags)]
    if raw_temp is not None:
        fields += [str(raw_temp), f"{temp_tick:08X}"]
    return ",".join(fields) + "\n"


def test_pm_parse():
    """旧 15 字段和新 17 字段 PM 都能解析，旧帧不伪造温度。

    压力字段单位 0.1 Pa，温度字段为原始计数；旧帧缺温度时应保持空值，
    不能填零冒充有效温度。
    """
    old = parse_line(_pm_line(0xFFFFFFFF, 1, 1000000, 0x10,
                              [0, 0, 0, 0], 0, 0, 0, 5, 0, 0x13))
    assert old["kind"] == "PM"
    assert old["temp_raw"] is None and old["temp_tick"] is None
    assert old["est_flags"] == 3 and old["pm_armed"] == 1
    new = parse_line(_pm_line(0xFFFFFFFF, 2, 1000000, 0x10,
                              [60, 60, 60, 60], -255, 0, 0, 5, 1, 0x33,
                              93000, 0x08))
    assert new["kind"] == "PM"
    assert new["temp_raw"] == 93000 and new["temp_tick"] == 8
    assert new["pm_temp_valid"] == 1
    assert new["pm_drop"] == 1 and new["p_01pa"] == 1000000
    assert new["pwm0"] == 60 and new["hb_mm"] == -255


def test_pm_measurement_plot():
    """三张图：PM 四路 PWM/均值、HB（m）、相对压力（Pa）；K3 关闭照常。"""
    os.environ["BARO_COMP_HEADLESS"] = "1"

    class W:
        def __init__(self):
            self.queue = queue.Queue()
            self.error = ""
            self.counts = {"PM": 4, "K6": 1, "B6": 1}
            self.bad = 0
            self.last_b6 = {"est_flags": 3, "p_01pa": 999900,
                            "hb_mm": 1000}
            self.last_k6 = {"k3_mode": 0}

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    dt = 1.0 / 64.0
    base = {
        "kind": "PM", "est_flags": 3, "temp_raw": 93000,
        "temp_tick": 0x1000, "pm_ctrl_tick": 0x1000 + 240000,
        "pm_temp_valid": 1, "pm_drop": 0,
    }
    for i, (pwm, p, hb) in enumerate((
            (0, 1000000, 0),
            (60, 1000030, -255),
            (190, 1000140, -1190),
            (0, 1000005, -42))):
        rec = dict(base)
        rec.update({"rel_s": i * dt, "seq": i + 1,
                    "pwm0": pwm, "pwm1": pwm, "pwm2": pwm, "pwm3": pwm,
                    "p_01pa": p, "hb_mm": hb})
        w.queue.put(rec)
    # K3 关闭的 K6 和一条 B6；PM 存在时应优先使用 PM。
    w.queue.put({"kind": "K6", "rel_s": 1.5 * dt, "seq": 1,
                 "k3_mode": 0, "k3_h_mm": 500, "k3_vz_mm_s": 50})
    w.queue.put({"kind": "B6", "rel_s": 2.5 * dt, "seq": 1,
                 "est_flags": 3, "p_01pa": 999900, "hb_mm": 1000,
                 "pwm0": 0, "pwm1": 0, "pwm2": 0, "pwm3": 0})
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot.mode == "baro64"
    assert list(plot.l_pwm4[0].get_ydata()) == [0, 60, 190, 0]
    assert list(plot.l_est_height.get_ydata()) == [0, 60, 190, 0]
    assert list(plot.lines[0].get_ydata()) == [0, -0.255, -1.19, -0.042]
    assert list(plot.l_vz.get_ydata()) == [0, 3.0, 14.0, 0.5]
    status = plot.status.get_text()
    assert "绝对压力 100000.5 Pa" in status
    assert "温度 93000 LSB" in status
    assert "HB零点 就绪" in status
    assert "PM 64.0 Hz" in status and "断点 0" in status
    plot.timer.stop()


def _pm_rec(rel, seq, pwm, p, hb=0):
    return {
        "kind": "PM", "rel_s": rel, "seq": seq,
        "pwm0": pwm, "pwm1": pwm, "pwm2": pwm, "pwm3": pwm,
        "p_01pa": p, "hb_mm": hb, "est_flags": 3,
        "temp_raw": 93000, "temp_tick": 0x1000,
        "pm_ctrl_tick": 0x1000 + 240000, "pm_temp_valid": 1,
        "pm_drop": 0,
    }


class _PMWorker:
    def __init__(self):
        self.queue = queue.Queue()
        self.error = ""
        self.counts = {"PM": 0}
        self.bad = 0
        self.last_b6 = None
        self.last_k6 = None

    def stop(self):
        pass

    def join(self, timeout=None):
        pass


def test_pressure_baseline_lock():
    """起始停桨锁存基准；缓存裁剪、回零和数据源切换都不改写已锁值。

    新一轮会话重新建立基准；缺少起始停桨段时提示基准缺失，
    相对压力曲线保持为空。压力单位 0.1 Pa，垂速由相对压力换算为 mm/s。
    """
    os.environ["BARO_COMP_HEADLESS"] = "1"
    w = _PMWorker()
    seq = 0
    for i in range(10):
        w.queue.put(_pm_rec(i * 0.01, seq + 1, 0, 1000000))
        seq += 1
    w.queue.put(_pm_rec(0.11, seq + 1, 60, 1000165, -140))
    seq += 1
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._p0_01pa == 1000000
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    assert "基准已锁" in plot.status.get_text()

    # 真实缓存裁剪：3 万条以上后旧记录被删除，基准不能变。
    for i in range(30050):
        w.queue.put(_pm_rec(0.12 + i * 0.001, seq + 1, 190, 1000100))
        seq += 1
    w.queue.put(_pm_rec(31.0, seq + 1, 60, 1000165, -140))
    seq += 1
    plot._refresh()
    assert len(plot.records) < 30001
    assert plot._p0_01pa == 1000000
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9

    # 再次回零不改写基准。
    w.queue.put(_pm_rec(31.01, seq + 1, 0, 1000000))
    seq += 1
    plot._refresh()
    assert plot._p0_01pa == 1000000
    assert abs(plot.l_vz.get_ydata()[-1]) < 1e-9

    # 混合 B6 不能让已锁存基准随数据源切换。
    w.queue.put({"kind": "B6", "rel_s": 31.02, "seq": 1,
                 "p_01pa": 999900, "hb_mm": 0, "est_flags": 3,
                 "pwm0": 0, "pwm1": 0, "pwm2": 0, "pwm3": 0})
    plot._refresh()
    assert plot._p0_01pa == 1000000

    # 新一轮重新建立基准。
    w2 = _PMWorker()
    seq2 = 0
    for i in range(5):
        w2.queue.put(_pm_rec(i * 0.01, seq2 + 1, 0, 1000200))
        seq2 += 1
    w2.queue.put(_pm_rec(0.06, seq2 + 1, 60, 1000365, -140))
    plot2 = HeightEstPlot(w2, "unused.csv", window=5.0)
    plot2.build()
    plot2._refresh()
    assert plot2._p0_01pa == 1000200
    assert abs(plot2.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    plot.timer.stop()
    plot2.timer.stop()

    # 缺少起始停桨段时提示基准缺失。
    w3 = _PMWorker()
    w3.queue.put(_pm_rec(0.0, 1, 60, 1000165, -140))
    plot3 = HeightEstPlot(w3, "unused.csv", window=5.0)
    plot3.build()
    plot3._refresh()
    assert plot3._baseline_state == "missing"
    assert "基准缺失" in plot3.status.get_text()
    plot3.timer.stop()


def _b6_rec(rel, p, pwm, seq=1, hb=0):
    return {
        "kind": "B6", "rel_s": rel, "seq": seq,
        "pwm0": pwm, "pwm1": pwm, "pwm2": pwm, "pwm3": pwm,
        "p_01pa": p, "hb_mm": hb, "est_flags": 3,
    }


def test_baseline_mixed_arrival():
    """有 PM 时只用 PM 的板端时间和同源 PWM 定基准，B6 先到不提前定值。

    基准取起始停桨段的中位数；锁定后交错到达的 B6/PM 帧不得改变基准，
    也不得让候选列表继续增长。
    """
    os.environ["BARO_COMP_HEADLESS"] = "1"

    # 场景 1：B6 10 ms 先到，PM 0 ms 更早；基准应为 1000000。
    w = _PMWorker()
    w.queue.put(_b6_rec(0.010, 999900, 60))
    w.queue.put(_pm_rec(0.000, 1, 0, 1000000))
    w.queue.put(_pm_rec(0.015, 2, 60, 1000165, -140))
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_source == "PM" and plot._pm_seen
    assert plot._p0_01pa == 1000000
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    assert "基准缺失" not in plot.status.get_text()
    assert plot._baseline_candidates == []

    # 锁定后连续交错运行档 B6/PM，逐次刷新：基准和候选都不能变。
    for i in range(4):
        w.queue.put(_b6_rec(0.020 + i * 0.010, 999800 + i, 190, i + 1))
        w.queue.put(_pm_rec(0.025 + i * 0.010, 3 + i, 190,
                            1000165, -140))
        plot._refresh()
        assert plot._baseline_state == "locked"
        assert plot._baseline_source == "PM" and plot._pm_seen
        assert plot._p0_01pa == 1000000
        assert plot._baseline_candidates == []
        assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
        assert "基准缺失" not in plot.status.get_text()
    plot.timer.stop()

    # 场景 2：PM 0 ms、B6 10 ms、PM 5 ms、PM 15 ms；
    # 基准应为 PM 停桨段中位数 1000050，末点 16.5 Pa。
    w2 = _PMWorker()
    w2.queue.put(_pm_rec(0.000, 1, 0, 1000000))
    w2.queue.put(_b6_rec(0.010, 999900, 60))
    w2.queue.put(_pm_rec(0.005, 2, 0, 1000100))
    w2.queue.put(_pm_rec(0.015, 3, 60, 1000215, -140))
    plot2 = HeightEstPlot(w2, "unused.csv", window=5.0)
    plot2.build()
    plot2._refresh()
    assert plot2._baseline_state == "locked"
    assert plot2._baseline_source == "PM" and plot2._pm_seen
    assert plot2._p0_01pa == 1000050
    assert abs(plot2.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    assert "基准缺失" not in plot2.status.get_text()
    assert plot2._baseline_candidates == []

    for i in range(4):
        w2.queue.put(_b6_rec(0.020 + i * 0.010, 999800 + i, 190, i + 1))
        w2.queue.put(_pm_rec(0.025 + i * 0.010, 4 + i, 190,
                             1000215, -140))
        plot2._refresh()
        assert plot2._baseline_state == "locked"
        assert plot2._baseline_source == "PM" and plot2._pm_seen
        assert plot2._p0_01pa == 1000050
        assert plot2._baseline_candidates == []
        assert abs(plot2.l_vz.get_ydata()[-1] - 16.5) < 1e-9
        assert "基准缺失" not in plot2.status.get_text()
    plot2.timer.stop()


def test_baseline_no_candidate_growth():
    """PM 锁定后追加 2048 条运行档 PM，候选列表不得增长，避免内存累积。"""
    os.environ["BARO_COMP_HEADLESS"] = "1"
    w = _PMWorker()
    w.queue.put(_pm_rec(0.000, 1, 0, 1000000))
    w.queue.put(_pm_rec(0.015, 2, 60, 1000165, -140))
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_candidates == []
    seq = 2
    for i in range(2048):
        w.queue.put(_pm_rec(0.020 + i * 0.005, seq + 1, 190, 1000100))
        seq += 1
    w.queue.put(_pm_rec(10.30, seq + 1, 60, 1000165, -140))
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_source == "PM" and plot._pm_seen
    assert plot._p0_01pa == 1000000
    assert plot._baseline_candidates == []
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    assert "基准缺失" not in plot.status.get_text()
    plot.timer.stop()


def test_b6_baseline():
    """纯 B6 会话保留兼容：由起始停桨段和首次升档确定基准。

    基准锁定后相对压力应回到 0 附近，升档后的压力差换算为向上垂速。
    """
    os.environ["BARO_COMP_HEADLESS"] = "1"
    w = _PMWorker()
    seq = 0
    for i in range(10):
        w.queue.put(_b6_rec(i * 0.06, 1000000, 0, seq + 1))
        seq += 1
    w.queue.put(_b6_rec(0.60, 1000165, 60, seq + 1, -140))
    seq += 1
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_source == "B6"
    assert plot._p0_01pa == 1000000
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    assert "基准缺失" not in plot.status.get_text()
    plot.timer.stop()


def _b6_locked_plot():
    """逐帧刷新建立 B6 锁定基准：0/0.300 s 停桨，0.510 s 升档。"""
    w = _PMWorker()
    plot = HeightEstPlot(w, "unused.csv", window=5.0)
    plot.build()
    w.queue.put(_b6_rec(0.000, 1000000, 0, 1))
    plot._refresh()
    w.queue.put(_b6_rec(0.300, 1000000, 0, 2))
    plot._refresh()
    w.queue.put(_b6_rec(0.510, 1000165, 60, 3, -140))
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_source == "B6"
    assert plot._p0_01pa == 1000000
    return w, plot


def test_b6_to_pm_switch():
    """B6 锁定后首条 PM 切换基准：清空旧基准，按 PM 重新判定。

    首条 PM 若是停桨样本，则暂不定值并在后续升档样本上锁定；
    若首条 PM 已是运行档，则提示基准缺失而不是沿用 B6 基准。
    """
    os.environ["BARO_COMP_HEADLESS"] = "1"

    # 首条 PM 是停桨样本：清空 B6 基准，按 PM 暂定 1000200，显示 0.0 Pa。
    w, plot = _b6_locked_plot()
    w.queue.put(_pm_rec(0.600, 1, 0, 1000200))
    plot._refresh()
    assert plot._pm_seen
    assert plot._baseline_state == "collecting"
    assert plot._p0_01pa is None
    assert abs(plot.l_vz.get_ydata()[-1]) < 1e-9
    assert "基准缺失" not in plot.status.get_text()
    w.queue.put(_pm_rec(0.615, 2, 60, 1000365, -140))
    plot._refresh()
    assert plot._baseline_state == "locked"
    assert plot._baseline_source == "PM"
    assert plot._p0_01pa == 1000200
    assert abs(plot.l_vz.get_ydata()[-1] - 16.5) < 1e-9
    plot.timer.stop()

    # 首条 PM 已是运行档：应提示基准缺失，相对压力曲线为空。
    w2, plot2 = _b6_locked_plot()
    w2.queue.put(_pm_rec(0.600, 1, 60, 1000200, -140))
    plot2._refresh()
    assert plot2._pm_seen
    assert plot2._baseline_state == "missing"
    assert plot2._p0_01pa is None
    assert len(plot2.l_vz.get_ydata()) == 0
    assert "基准缺失" in plot2.status.get_text()
    plot2.timer.stop()


def test_pm_mixed_csv():
    """混合 PM/B6/K6、tick 回绕和 PM 序号断点写入同一张 CSV。

    tick 回绕后相对时间仍应单调；PM 序号断点应被统计并保留在 CSV。
    """
    tmp = Path(tempfile.gettempdir()) / (
        f"pm_mixed_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "pm_mixed.csv"
    chunks = [
        _pm_line(0xFFFFFFFF, 1, 1000000, 0x18, [0, 0, 0, 0],
                 0, 0, 0, 4, 0, 0x13).encode(),
        _b6_line(0x00000008, 1, 0).encode(),
        _k6_line(0x0000000C, 1, 0, 0, 800, 100).encode(),
        _pm_line(0x00000010, 2, 1000030, 0x20, [60, 60, 60, 60],
                 -255, 0, 0, 4, 0, 0x33, 93000, 0x00000008).encode(),
        _pm_line(0x00000020, 4, 1000140, 0x30, [190, 190, 190, 190],
                 -1190, 0, 0, 4, 0, 0x33, 93000, 0x00000018).encode(),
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
    assert worker.counts["PM"] == 3
    assert worker.counts["B6"] == 1 and worker.counts["K6"] == 1
    assert worker.seq_gaps >= 1
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    pm = [r for r in rows if r["kind"] == "PM"]
    assert len(pm) == 3
    assert pm[0]["temp_raw"] == "" and pm[0]["temp_tick"] == ""
    assert pm[1]["temp_raw"] == "93000" and pm[1]["temp_tick"] == "8"
    assert pm[1]["p_01pa"] == "1000030"
    assert pm[1]["pwm0"] == "60" and pm[1]["pm_ctrl_tick"] == "32"
    assert 0 < float(pm[1]["rel_s"]) < 1e-5
    assert int(pm[2]["tick"]) > int(pm[1]["tick"])
    assert float(pm[2]["rel_s"]) >= float(pm[1]["rel_s"])
    k6 = [r for r in rows if r["kind"] == "K6"][0]
    assert k6["k3_mode"] == "0"
    b6 = [r for r in rows if r["kind"] == "B6"][0]
    assert b6["hb_mm"] == "0"
    path.unlink()
    tmp.rmdir()


def test_k6_csv():
    """旧 20 列纯 P 的 K6 诊断帧应写入 CSV，且 B6 解析不受影响。

    缺串级新增字段时 CSV 对应列留空，不能误填默认值。
    """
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
    """K3 串级 K6 帧应解析出目标垂速、基础 PWM 和限幅状态。

    目标垂速单位 mm/s，基础 PWM 为原始计数，限幅位按位域保留。
    """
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
    """悬停 166 列 K6 帧应解析出固定基准 PWM 和过渡偏置。

    新增字段存在时必须读取真实值，不能被旧列布局的默认值覆盖。
    """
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
    """旧 BH 模式仍保持两行布局，不显示压力行；收到 B6 后恢复三行布局。"""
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
    test_pm_parse()
    test_pm_measurement_plot()
    test_pm_mixed_csv()
    test_pressure_baseline_lock()
    test_baseline_mixed_arrival()
    test_baseline_no_candidate_growth()
    test_b6_to_pm_switch()
    test_b6_baseline()
    test_k6_csv()
    test_k6_cascade_csv()
    test_k6_hover_csv()
    test_legacy_layout()
    print("PASS telemetry ui: PM PWM/HB/relative pressure, K3 off, "
          "tick wrap, mixed CSV, temperature, old/new PM parse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
