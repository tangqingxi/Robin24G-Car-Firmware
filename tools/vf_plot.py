#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hb、h、vz 三曲线窗口；绘图降频，CSV 全量落盘。"""
import os
import queue

import matplotlib
if not os.environ.get("VF_HEADLESS"):
    matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np

PLOT_MS = 100


class VfPlot:
    def __init__(self, worker, csv_path, window):
        self.worker = worker
        self.csv_path = csv_path
        self.window = max(float(window or 10.0), 2.0)
        self.records = []
        self.closed = False
        self.timer = None

    def build(self):
        self.fig, (self.ax_hb, self.ax_h, self.ax_vz) = plt.subplots(
            3, 1, sharex=True, figsize=(11, 8))
        self.l_hb, = self.ax_hb.plot([], [], color="#1f77b4", lw=1.1)
        self.l_h, = self.ax_h.plot([], [], color="#2ca02c", lw=1.1)
        self.l_vz, = self.ax_vz.plot([], [], color="#d62728", lw=1.1)
        self.ax_hb.set_ylabel("hb (m)")
        self.ax_h.set_ylabel("h (m)")
        self.ax_vz.set_ylabel("vz (m/s)")
        self.ax_vz.set_xlabel("board time (s, 24 MHz tick)")
        self.ax_hb.set_title("HB / fused h / vz  (NED down positive)")
        for ax in (self.ax_hb, self.ax_h, self.ax_vz):
            ax.grid(True, alpha=0.3)
        self.status = self.fig.text(0.01, 0.01, "", fontsize=9)
        self.fig.subplots_adjust(left=0.08, right=0.98, top=0.94, bottom=0.10)
        self.fig.canvas.mpl_connect("close_event", self._close)
        self.timer = self.fig.canvas.new_timer(interval=PLOT_MS)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _drain(self):
        while True:
            try:
                self.records.append(self.worker.sample_queue.get_nowait())
            except queue.Empty:
                return
        if len(self.records) > 30000:
            del self.records[:8000]

    def _series(self, kind, key):
        xs, ys, prev = [], [], None
        if kind == "VF":
            # VF 约 10 Hz；0.15 s 允许正常 0.10 s 连线，缺一帧断开。
            gap = 0.15
        else:
            # HBV 周期由数据自身决定，兼容 1 Hz 和 8 Hz。
            ts = sorted(r["rel_s"] for r in self.records if r["kind"] == kind)
            ds = [ts[i + 1] - ts[i] for i in range(len(ts) - 1)
                  if ts[i + 1] > ts[i]]
            gap = (sorted(ds)[len(ds) // 2] * 1.5) if ds else 1.6
        for r in self.records:
            if r["kind"] != kind:
                continue
            x = r["rel_s"]
            if prev is not None and x - prev > gap:
                xs.append(x)
                ys.append(np.nan)
            xs.append(x)
            ys.append(r[key] if r["valid"] else np.nan)
            prev = x
        return xs, ys

    def _refresh(self):
        self._drain()
        if not self.records:
            return
        now = max(r["rel_s"] for r in self.records)
        x0 = max(0.0, now - self.window)
        for kind, key, ax, line in (
                ("HBV", "hb_m", self.ax_hb, self.l_hb),
                ("VF", "h_m", self.ax_h, self.l_h),
                ("VF", "vz_mps", self.ax_vz, self.l_vz)):
            xs, ys = self._series(kind, key)
            if xs:
                line.set_data(xs, ys)
                ax.set_xlim(x0, max(x0 + self.window, now))
                ax.relim()
                ax.autoscale_view(scalex=False, scaley=True)
        hs = [r for r in self.records if r["kind"] == "HBV"]
        vs = [r for r in self.records if r["kind"] == "VF"]
        last_h = hs[-1] if hs else None
        last_v = vs[-1] if vs else None
        self.status.set_text(
            "hb=%.3f m  h=%.3f m  vz=%.4f m/s  az=%.4f m/s^2  "
            "bias=%.4f ready=%s  HB %.2f Hz VF %.1f Hz" % (
                last_h["hb_m"] if last_h else float("nan"),
                last_v["h_m"] if last_v else float("nan"),
                last_v["vz_mps"] if last_v else float("nan"),
                last_v["az_mps2"] if last_v else float("nan"),
                last_v["bias_m"] if last_v else float("nan"),
                last_v["ready"] if last_v else "?",
                len(hs) / max(now, 1e-6), len(vs) / max(now, 1e-6)))
        self.fig.canvas.draw_idle()

    def _close(self, event):
        self.closed = True
        self.worker.stop()
        self.worker.join(timeout=2.0)
        try:
            self.timer.stop()
        except Exception:
            pass
        print(f"VF/HB CSV：{self.csv_path}")

    def run(self):
        self.build()
        try:
            plt.show()
        finally:
            if not self.closed:
                self.worker.stop()
                self.worker.join(timeout=2.0)
                print(f"VF/HB CSV：{self.csv_path}")
