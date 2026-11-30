#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自动定高 UART 曲线：离线绘图与实时滚动模式。"""
import argparse
import csv
import datetime
import os
import time

import serial

Q16 = 65536
LIVE_WINDOW_S = 12.0


class TickClock:
    def __init__(self):
        self.last = None
        self.unwrapped = 0
        self.base = None

    def add(self, raw):
        raw = int(raw) & 0xFFFFFFFF
        if self.last is None:
            self.unwrapped = raw
        else:
            d = (raw - self.last + 0x80000000) & 0xFFFFFFFF
            d -= 0x80000000
            self.unwrapped += d
        self.last = raw
        if self.base is None:
            self.base = self.unwrapped
        return (self.unwrapped - self.base) / 24000000.0


def parse_frame(line, clk):
    line = line.strip()
    if not line.startswith("AT,"):
        return None
    p = line.split(",")
    if len(p) != 8:
        return None
    try:
        tick = int(p[1])
        h = int(p[2]) / 1000.0
        hb = int(p[3]) / 1000.0
        vz = int(p[4]) / 1000.0
        valid = int(p[5])
        new = int(p[6])
        pwm = int(p[7])
    except ValueError:
        return None
    return [clk.add(tick), h, hb, vz, valid, new, pwm, tick]


def save_csv(path, rows):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "h_est_m", "hb_m", "vz_est_mps",
                    "valid", "new_hb", "pwm", "tick"])
        w.writerows(rows)


def draw_live(ax, rows):
    # 图上采用“向上为正”，CSV 仍保留固件 NED 原始符号。
    ax[0].clear()
    ax[1].clear()
    if not rows:
        ax[0].text(0.5, 0.5, "等待串口数据", ha="center", va="center",
                   transform=ax[0].transAxes, fontsize=12)
        ax[0].set_ylabel("height (m, up +)")
        ax[1].set_ylabel("vz (m/s, up +)")
        return
    t = [r[0] for r in rows]
    h = [-r[1] if r[4] else float("nan") for r in rows]
    hb = [-r[2] if r[4] else float("nan") for r in rows]
    vz = [-r[3] if r[4] else float("nan") for r in rows]
    ax[0].plot(t, h, label="h_est (TwoStage)", lw=1.5)
    ax[0].plot(t, hb, label="HB latest", lw=1.0)
    ax[0].scatter([r[0] for r in rows if r[5]],
                  [-r[2] for r in rows if r[5]], s=8, label="new HB")
    ax[0].set_ylabel("height (m, up +)")
    ax[0].set_title("实时高度：向上为正；CSV 保留 NED")
    ax[0].grid(); ax[0].legend(loc="upper left")
    ax[1].plot(t, vz, color="tab:red", label="vz_est")
    ax[1].axhline(0, color="gray", lw=0.5)
    ax[1].set_ylabel("vz (m/s, up +)")
    ax[1].set_xlabel("板端 tick 时间 (s)")
    ax[1].grid(); ax[1].legend(loc="upper left")
    x0 = t[-1] - LIVE_WINDOW_S
    ax[0].set_xlim(max(x0, t[0]), max(t[-1], t[0] + 1.0))
    ax[1].set_xlim(ax[0].get_xlim())
    ax[0].relim(); ax[0].autoscale_view(scalex=False, scaley=True)
    ax[1].relim(); ax[1].autoscale_view(scalex=False, scaley=True)


def run_live(a, out):
    import matplotlib.pyplot as plt
    plt.ion()
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.canvas.manager.set_window_title("自动定高 UART 曲线")
    draw_live(ax, [])
    fig.tight_layout()
    fig.canvas.draw()
    clk = TickClock()
    rows = []
    ser = None
    src = None
    if a.file:
        src = open(a.file, "r", encoding="ascii", errors="replace")
    else:
        ser = serial.Serial(a.port, a.baud, timeout=0)
    buf = b""
    t0 = time.time()
    try:
        while plt.fignum_exists(fig.number):
            if a.file:
                line = src.readline()
                if line:
                    rec = parse_frame(line, clk)
                    if rec:
                        rows.append(rec)
                        draw_live(ax, rows)
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()
                else:
                    src.close()
                    src = None
                    a.file = ""
            elif ser:
                chunk = ser.read(4096)
                if not chunk:
                    chunk = ser.read(max(1, ser.in_waiting))
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        rec = parse_frame(raw.decode("ascii", errors="replace"), clk)
                        if rec:
                            rows.append(rec)
                    draw_live(ax, rows)
                    fig.canvas.draw_idle()
                    fig.canvas.flush_events()
            if a.duration and time.time() - t0 >= a.duration:
                break
            plt.pause(0.02)
            if len(rows) and time.time() - t0 < a.duration and not a.file:
                pass
    finally:
        if ser:
            ser.close()
        if src:
            src.close()
        plt.close(fig)
    save_csv(out, rows)
    print("samples", len(rows), "csv", out)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="")
    ap.add_argument("--file", default="")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=float, default=0.0)
    ap.add_argument("--csv", default="")
    ap.add_argument("--png", default="")
    ap.add_argument("--live", action="store_true")
    a = ap.parse_args()
    out = a.csv or ("data/logs/alt_curve_%s.csv" %
                    datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    if a.live:
        run_live(a, out)
        return

    ser = None
    src = None
    if a.file:
        src = open(a.file, "r", encoding="ascii", errors="replace")
    else:
        ser = serial.Serial(a.port, a.baud, timeout=0.2)
    clk = TickClock()
    rows = []
    t0 = time.time()
    try:
        while not a.duration or time.time() - t0 < a.duration:
            if src:
                raw = src.readline()
                if not raw:
                    break
                line = raw.strip()
            else:
                line = ser.readline().decode("ascii", errors="replace").strip()
            rec = parse_frame(line, clk)
            if rec:
                rows.append(rec)
    finally:
        if ser:
            ser.close()
        if src:
            src.close()
    save_csv(out, rows)
    print("samples", len(rows), "csv", out)
    if not rows:
        return
    import matplotlib.pyplot as plt
    # 离线图沿用固件 NED 方向，便于和旧图对照。
    t = [r[0] for r in rows]
    h = [r[1] if r[4] else float("nan") for r in rows]
    hb = [r[2] if r[4] else float("nan") for r in rows]
    vz = [r[3] if r[4] else float("nan") for r in rows]
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(t, h, label="h_est (TwoStage)", lw=1.5)
    ax[0].plot(t, hb, label="HB latest", lw=1.0)
    ax[0].scatter([r[0] for r in rows if r[5]], [r[2] for r in rows if r[5]],
                  s=8, label="new HB")
    ax[0].set_ylabel("height (m, NED down +)")
    ax[0].set_title("NED: down is positive")
    ax[0].grid(); ax[0].legend()
    ax[1].plot(t, vz, color="tab:red", label="vz_est")
    ax[1].axhline(0, color="gray", lw=0.5)
    ax[1].set_ylabel("vz (m/s, down +)")
    ax[1].set_xlabel("board tick time (s)")
    ax[1].grid(); ax[1].legend()
    fig.tight_layout()
    if a.png:
        fig.savefig(a.png, dpi=130)
        print("png", a.png)
    else:
        plt.show()


if __name__ == "__main__":
    main()
