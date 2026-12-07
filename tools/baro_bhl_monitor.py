#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""气压低通 BHL 串口监视器（64 Hz 高度 / 200 Hz 高度+单路垂速）。

界面固定五行：
  1. HB / 5 Hz / 10 Hz / 20 Hz 四路高度叠加；
  2-5. HB、5 Hz、10 Hz、20 Hz 分别单独显示。
高度单位 cm，符号与 BHL 帧一致（向上为正）；时间轴用 pressure_tick。
默认打开即采集，关窗保存 CSV。命令：
  python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_bhl.csv
"""
import argparse
import csv
import datetime
import os
import queue
import threading
import time
from pathlib import Path

import matplotlib
if os.environ.get("BARO_BHL_HEADLESS"):
    matplotlib.use("Agg")
else:
    matplotlib.use("TkAgg")
import matplotlib.pyplot as plt

from vf_monitor import TickClock

try:
    import serial
except ImportError:
    serial = None

BHL_CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "seq", "pressure_tick", "p_01pa",
    "hb_cm", "h5_cm", "h10_cm", "h20_cm",
    "vz_cm_s", "vz_ch", "valid", "tx_drop", "gap",
]

COLORS = {
    "hb": "#7f7f7f",
    "h5": "#1f77b4",
    "h10": "#ff7f0e",
    "h20": "#d62728",
    "vz": "#6a3d9a",
}
LABELS = {
    "hb": "HB 未滤波",
    "h5": "5 Hz 低通",
    "h10": "10 Hz 低通",
    "h20": "20 Hz 低通",
}
VZ_CH_NAMES = {0: "5 Hz", 1: "10 Hz", 2: "20 Hz"}


def parse_bhl_line(line):
    """解析 BHL 帧。

    64 Hz 高度帧 10 字段：
      BHL,seq,pressure_tick,p_01pa,hb_cm,h5_cm,h10_cm,h20_cm,valid,tx_drop
    200 Hz 单路垂速帧 12 字段：
      BHL,...,h20_cm,vz_cm_s,vz_ch,valid,tx_drop
    没有 vz 的旧帧仍兼容，vz_cm_s/vz_ch 记为 None。
    """
    p = line.strip().split(",")
    if p[0] != "BHL" or len(p) not in (10, 12):
        return None
    try:
        seq = int(p[1])
        tick = int(p[2], 16)
        pressure = int(p[3])
        hb, h5, h10, h20 = (int(v) for v in p[4:8])
        if len(p) == 12:
            vz = int(p[8])
            vz_ch = int(p[9])
            valid = int(p[10])
            drop = int(p[11])
            if vz_ch not in VZ_CH_NAMES:
                return None
        else:
            vz = None
            vz_ch = None
            valid = int(p[8])
            drop = int(p[9])
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    if not (0 <= valid <= 1) or not (0 <= drop <= 0xFFFFFFFF):
        return None
    return {
        "seq": seq, "pressure_tick": tick, "p_01pa": pressure,
        "hb_cm": hb, "h5_cm": h5, "h10_cm": h10, "h20_cm": h20,
        "vz_cm_s": vz, "vz_ch": vz_ch,
        "valid": valid, "tx_drop": drop,
    }


class BhlWorker(threading.Thread):
    """串口读 BHL 行，写 CSV，并把记录放入绘图队列。"""

    def __init__(self, source, csv_path, sample_queue, duration=0, clock=None):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = str(csv_path)
        self.queue = sample_queue
        self.duration = duration
        if clock is None:
            clock = TickClock()
        self.clock = clock
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.seq_gaps = 0
        self.seq_lost = 0
        self.last_seq = None
        self.last_tx_drop = None
        self.start_wall = time.time()
        self.error = ""

    def stop(self):
        self.stop_event.set()

    def run(self):
        tmp = self.csv_path + ".tmp"
        try:
            with open(tmp, "w", newline="", encoding="utf-8-sig") as fp:
                writer = csv.DictWriter(fp, fieldnames=BHL_CSV_FIELDS)
                writer.writeheader()
                while not self.stop_event.is_set():
                    raw = self.source.readline()
                    if not raw:
                        if (self.duration
                                and time.time() - self.start_wall >= self.duration):
                            break
                        time.sleep(0.01)
                        continue
                    line = raw.decode("ascii", errors="ignore").strip()
                    if not line.startswith("BHL,"):
                        continue
                    rec = parse_bhl_line(line)
                    if rec is None:
                        self.bad += 1
                        continue
                    now = time.time()
                    rec["recv_s"] = round(now - self.start_wall, 6)
                    rec["recv_epoch"] = round(now, 3)
                    rec["rel_s"] = round(
                        self.clock.add(rec["pressure_tick"]), 6)
                    gap = 0
                    if self.last_seq is not None:
                        if rec["seq"] != self.last_seq + 1:
                            gap = 1
                            self.seq_gaps += 1
                            if rec["seq"] > self.last_seq + 1:
                                self.seq_lost += rec["seq"] - self.last_seq - 1
                    rec["gap"] = gap
                    self.last_seq = rec["seq"]
                    self.last_tx_drop = rec["tx_drop"]
                    writer.writerow(rec)
                    self.records += 1
                    try:
                        self.queue.put_nowait(rec)
                    except queue.Full:
                        pass
            os.replace(tmp, self.csv_path)
        except Exception as exc:
            self.error = str(exc)
            try:
                if os.path.exists(tmp):
                    os.replace(tmp, self.csv_path)
            except OSError:
                pass
        finally:
            try:
                self.source.close()
            except Exception:
                pass


class BhlPlot:
    """六子图：高度四路叠加 + HB/5/10/20 Hz + 单路垂速。"""

    PLOT_MS = 100

    def __init__(self, worker, csv_path, window=20.0, duration=0):
        self.worker = worker
        self.csv_path = csv_path
        self.window = max(float(window or 20.0), 5.0)
        self.duration = duration
        self.records = []
        self.fig = None
        self.timer = None
        self._closed = False

    def build(self):
        if not os.environ.get("BARO_BHL_HEADLESS"):
            matplotlib.use("TkAgg")
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei",
                                           "Noto Sans CJK SC", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        self.fig, self.axes = plt.subplots(
            6, 1, sharex=True, figsize=(13.0, 13.6))
        self.fig.canvas.manager.set_window_title(
            "Robin_24G_Car BHL 气压低通诊断")
        (self.ax_all, self.ax_hb, self.ax_h5, self.ax_h10,
         self.ax_h20, self.ax_vz) = self.axes
        self.l_all = {}
        self.l_sep = {}
        for key in ("hb", "h5", "h10", "h20"):
            self.l_all[key] = self.ax_all.plot(
                [], [], color=COLORS[key], lw=1.2, label=LABELS[key])[0]
        self.l_sep["hb"] = self.ax_hb.plot(
            [], [], color=COLORS["hb"], lw=1.2)[0]
        self.l_sep["h5"] = self.ax_h5.plot(
            [], [], color=COLORS["h5"], lw=1.2)[0]
        self.l_sep["h10"] = self.ax_h10.plot(
            [], [], color=COLORS["h10"], lw=1.2)[0]
        self.l_sep["h20"] = self.ax_h20.plot(
            [], [], color=COLORS["h20"], lw=1.2)[0]
        self.l_vz = self.ax_vz.plot(
            [], [], color=COLORS["vz"], lw=1.2)[0]
        self.ax_all.set_title("四路气压高度叠加（同一 HB 输入）")
        self.ax_all.set_ylabel("高度 (cm，向上为正)")
        self.ax_all.legend(loc="upper right", fontsize=9, framealpha=0.6)
        for ax, key in zip(
                (self.ax_hb, self.ax_h5, self.ax_h10, self.ax_h20),
                ("hb", "h5", "h10", "h20")):
            ax.set_title(LABELS[key])
            ax.set_ylabel("高度 (cm，向上为正)")
            ax.grid(True, alpha=0.3)
        self.ax_all.grid(True, alpha=0.3)
        self.ax_vz.set_title("垂速（当前选中高度通道）")
        self.ax_vz.set_ylabel("垂速 (cm/s，向上为正)")
        self.ax_vz.grid(True, alpha=0.3)
        self.ax_vz.set_xlabel("板端相对时间 (s，pressure_tick)")
        self.status = self.fig.text(0.01, 0.005, "等待 BHL…", fontsize=9)
        self.fig.subplots_adjust(left=0.09, right=0.98, top=0.94,
                                 bottom=0.06, hspace=0.52)
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self.timer = self.fig.canvas.new_timer(interval=self.PLOT_MS)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _drain(self):
        while True:
            try:
                rec = self.worker.queue.get_nowait()
            except queue.Empty:
                return
            self.records.append(rec)
            if len(self.records) > 50000:
                del self.records[:15000]

    def _series(self, key):
        return ([r["rel_s"] for r in self.records],
                [r[key] for r in self.records])

    def _series_vz(self):
        points = [(r["rel_s"], r["vz_cm_s"]) for r in self.records
                  if r.get("vz_cm_s") is not None]
        return ([p[0] for p in points], [p[1] for p in points])

    def _refresh(self):
        self._drain()
        if not self.records:
            return
        for key in ("hb", "h5", "h10", "h20"):
            xs, ys = self._series(key + "_cm")
            self.l_all[key].set_data(xs, ys)
            self.l_sep[key].set_data(xs, ys)
        xs_vz, ys_vz = self._series_vz()
        self.l_vz.set_data(xs_vz, ys_vz)
        now = self.records[-1]["rel_s"]
        x0 = max(0.0, now - self.window)
        for ax in self.axes:
            ax.set_xlim(x0, max(x0 + self.window, now))
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        last = self.records[-1]
        ch = last.get("vz_ch")
        if ch is None:
            self.ax_vz.set_title("垂速（本帧无 vz）")
        else:
            self.ax_vz.set_title(
                f"垂速（选中 {VZ_CH_NAMES.get(ch, '?')} 高度）")
        vz = last.get("vz_cm_s")
        vz_text = "无" if vz is None else f"{vz} cm/s"
        msg = (f"seq={last['seq']} valid={last['valid']} "
               f"vz={vz_text} tx_drop={last['tx_drop']} "
               f"记录 {self.worker.records} 条 "
               f"seq_gap={self.worker.seq_gaps} 丢失={self.worker.seq_lost}")
        if self.worker.error:
            msg += f"  串口错误：{self.worker.error}"
        self.status.set_text(msg)
        self.fig.canvas.draw_idle()

    def _on_close(self, _event):
        self._closed = True
        try:
            self.timer.stop()
        except Exception:
            pass
        self.worker.stop()
        self.worker.join(timeout=2.0)
        print(f"BHL CSV：{self.csv_path}")

    def run(self):
        self.build()
        try:
            plt.show()
        finally:
            if not self._closed:
                try:
                    self.timer.stop()
                except Exception:
                    pass
                self.worker.stop()
                self.worker.join(timeout=2.0)
                print(f"BHL CSV：{self.csv_path}")


def make_csv_path(explicit):
    if explicit:
        return explicit
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    root = Path(__file__).resolve().parent.parent
    return str(root / "data" / "logs" / f"baro_bhl_{stamp}.csv")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="例如 COM14")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--csv", help="CSV 输出路径")
    parser.add_argument("--window", type=float, default=20.0)
    parser.add_argument("--duration", type=float, default=0)
    args = parser.parse_args()
    if serial is None:
        raise SystemExit("缺少 pyserial：pip install pyserial")
    csv_path = make_csv_path(args.csv)
    source = serial.Serial(args.port, args.baud, timeout=0.2)
    q = queue.Queue(maxsize=5000)
    worker = BhlWorker(source, csv_path, q, args.duration)
    worker.start()
    print(f"BHL CSV：{csv_path}")
    print("界面：四路叠加 + HB/5/10/20 Hz 分图；关窗保存。")
    BhlPlot(worker, csv_path, args.window, args.duration).run()


if __name__ == "__main__":
    main()
