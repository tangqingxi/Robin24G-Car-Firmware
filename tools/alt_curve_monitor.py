#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自动定高 UART 曲线：h_est、HB、vz_est 同轴显示。"""
import argparse
import csv
import datetime
import os
import time

import serial

Q16 = 65536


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="")
    ap.add_argument("--file", default="")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--csv", default="")
    ap.add_argument("--png", default="")
    a = ap.parse_args()
    out = a.csv or ("data/logs/alt_curve_%s.csv" %
                    datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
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
        while time.time() - t0 < a.duration:
            if src:
                raw = src.readline()
                if not raw:
                    break
                line = raw.strip()
            else:
                line = ser.readline().decode("ascii", errors="replace").strip()
            if not line.startswith("AT,"):
                continue
            p = line.split(",")
            if len(p) != 8:
                continue
            try:
                tick = int(p[1])
                h = int(p[2]) / 1000.0
                hb = int(p[3]) / 1000.0
                vz = int(p[4]) / 1000.0
                valid = int(p[5])
                new = int(p[6])
                pwm = int(p[7])
            except ValueError:
                continue
            rows.append([clk.add(tick), h, hb, vz, valid, new, pwm, tick])
    finally:
        if ser:
            ser.close()
        if src:
            src.close()
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "h_est_m", "hb_m", "vz_est_mps",
                    "valid", "new_hb", "pwm", "tick"])
        w.writerows(rows)
    print("samples", len(rows), "csv", out)
    if not rows:
        return
    import matplotlib.pyplot as plt
    t = [r[0] for r in rows]
    h = [r[1] if r[4] else float("nan") for r in rows]
    hb = [r[2] if r[4] else float("nan") for r in rows]
    vz = [r[3] if r[4] else float("nan") for r in rows]
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(t, h, label="h_est (TwoStage)", lw=1.5)
    ax[0].plot(t, hb, label="HB latest", lw=1.0)
    ax[0].scatter([r[0] for r in rows if r[5]], [r[2] for r in rows if r[5]],
                  s=8, label="new HB")
    ax[0].set_ylabel("height (m)")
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
