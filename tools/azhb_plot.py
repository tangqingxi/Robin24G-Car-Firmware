#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AZ/HB 双曲线窗口；绘图降频，CSV 由 AzHbWorker 全量写入。"""
import os
import time
import queue

import matplotlib
if not os.environ.get("AZHB_HEADLESS"):
    matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np

PLOT_MS = 100


class AzHbPlot:
    def __init__(self, worker, csv_path, window):
        self.worker = worker
        self.csv_path = csv_path
        self.window = max(float(window or 10.0), 2.0)
        self.records = []
        self.fig = None
        self.timer = None
        self._closed = False

    def build(self):
        self.fig, (self.ax_az, self.ax_hb) = plt.subplots(
            2, 1, sharex=True, figsize=(11, 7))
        self.az_line, = self.ax_az.plot([], [], color="#1f77b4", lw=1.2)
        self.hb_line, = self.ax_hb.plot([], [], color="#2ca02c", lw=1.2)
        self.ax_az.set_ylabel("az (m/s^2)")
        self.ax_hb.set_ylabel("hb (m)")
        self.ax_hb.set_xlabel("board time (s, 24 MHz tick)")
        self.ax_az.set_title("AZ / HB  (NED down positive: az>0 downward)")
        self.ax_az.grid(True, alpha=0.3)
        self.ax_hb.grid(True, alpha=0.3)
        self.status = self.fig.text(0.01, 0.01, "", fontsize=9)
        self.fig.subplots_adjust(left=0.08, right=0.98, top=0.93, bottom=0.10)
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self.timer = self.fig.canvas.new_timer(interval=PLOT_MS)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _drain(self):
        while True:
            try:
                rec = self.worker.sample_queue.get_nowait()
            except queue.Empty:
                return
            self.records.append(rec)
            if len(self.records) > 20000:
                del self.records[:5000]

    def _series(self, kind):
        xs, ys = [], []
        prev = None
        gap = 0.05 if kind == "AZ" else 1.6
        for rec in self.records:
            if rec["kind"] != kind:
                continue
            x = rec["rel_s"]
            if prev is not None and x - prev > gap:
                xs.append(x)
                ys.append(np.nan)  # 缺样断点
            y = rec["value"] / 1000.0 if rec["valid"] else np.nan
            xs.append(x)
            ys.append(y)
            prev = x
        return xs, ys

    def _refresh(self):
        self._drain()
        if not self.records:
            return
        now = max(r["rel_s"] for r in self.records)
        x0 = max(0.0, now - self.window)
        for kind, ax, line in (("AZ", self.ax_az, self.az_line),
                               ("HB", self.ax_hb, self.hb_line)):
            xs, ys = self._series(kind)
            if xs:
                line.set_data(xs, ys)
                ax.set_xlim(x0, max(x0 + self.window, now))
                ax.relim()
                ax.autoscale_view(scalex=False, scaley=True)
        az = [r for r in self.records if r["kind"] == "AZ" and now - r["rel_s"] <= 5.0]
        hb = [r for r in self.records if r["kind"] == "HB" and now - r["rel_s"] <= 5.0]
        last_az = az[-1] if az else None
        last_hb = hb[-1] if hb else None
        az_rate = len(az) / 5.0
        hb_rate = len(hb) / 5.0
        az_text = "az=--" if not last_az else (
            f"az={last_az['value']/1000.0:+.3f} m/s^2 valid={last_az['valid']}")
        hb_text = "hb=--" if not last_hb else (
            f"hb={last_hb['value']/1000.0:+.2f} m valid={last_hb['valid']}")
        zero = "?" if not last_hb else str(last_hb["zero_ready"])
        st = [r for r in self.records if r["kind"] == "ST"]
        stt = "" if not st else (
            f"  ST: pwm={st[-1]['pwm_max']} full={st[-1]['full_max']} "
            f"remain={st[-1]['remain_min']} miss={st[-1]['missed']}")
        self.status.set_text(
            f"{az_text}  rate={az_rate:.1f} Hz | {hb_text}  rate={hb_rate:.2f} Hz "
            f"| zero_ready={zero}{stt}{'  ERROR:'+self.worker.error if self.worker.error else ''}")
        self.fig.canvas.draw_idle()

    def _on_close(self, event):
        self._closed = True
        self.worker.stop()
        self.worker.join(timeout=2.0)
        try:
            self.timer.stop()
        except Exception:
            pass
        print(f"AZ/HB CSV：{self.csv_path}")

    def run(self):
        self.build()
        try:
            plt.show()
        finally:
            if not self._closed:
                self.worker.stop()
                self.worker.join(timeout=2.0)
                print(f"AZ/HB CSV：{self.csv_path}")
