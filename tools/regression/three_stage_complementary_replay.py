#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三阶互补滤波离线回放：h、vz、在线剩余 AZ 零偏 b。"""
import csv
import math
import struct
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(r"E:\泡沫纸飞机\code")
sys.path.insert(0, str(ROOT / "tools" / "regression"))
import two_stage_complementary_replay as base  # noqa: E402

Q16 = 65536
BIAS = 3.313
BIAS_T0, BIAS_T1 = 5.0, 10.0
OUT = ROOT / "data" / "logs" / "three_stage_metrics.csv"
FIG = ROOT / "data" / "logs" / "three_stage_replay.png"


def slope(hb, n, t):
    z = [x for x in hb if x[0] <= t][-n:]
    if len(z) < 2:
        return 0.0
    mt = sum(x[0] for x in z) / len(z)
    mh = sum(x[1] for x in z) / len(z)
    den = sum((x[0] - mt) ** 2 for x in z)
    return sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0.0


def two_stage_fixed(az, hb, h0, wv=0.95, wh=0.95, n=8):
    ev = [(t, 0, a) for t, a in az] + [(t, 1, h) for t, h in hb]
    ev.sort(key=lambda x: (x[0], x[1]))
    h, vz = h0, 0.0
    last_t = az[0][0]
    last_a = 0.0
    out = []
    for t, kind, v in ev:
        dt = max(0.0, t - last_t)
        if kind == 0:
            a = v
            vz_pred = vz + a * dt
            h_pred = h + vz * dt + 0.5 * a * dt * dt
            last_a = a
            last_t = t
            h, vz = h_pred, vz_pred
            out.append((t, h, vz, 0.0, 0))
        else:
            a = last_a
            vz_pred = vz + a * dt
            h_pred = h + vz * dt + 0.5 * a * dt * dt
            h = (1 - wh) * h_pred + wh * v
            vz = (1 - wv) * vz_pred + wv * slope(hb, n, t)
            last_t = t
            out.append((t, h, vz, 0.0, 1))
    return out


def three_stage(az, hb, h0, kh, kv, kb, b_limit, b_rate):
    ev = [(t, 0, a) for t, a in az] + [(t, 1, h) for t, h in hb]
    ev.sort(key=lambda x: (x[0], x[1]))
    h, vz, b = h0, 0.0, 0.0
    last_t = az[0][0]
    last_a = 0.0
    out = []
    sat = ratel = bad = 0
    for t, kind, v in ev:
        dt = max(0.0, t - last_t)
        if kind == 0:
            a = v - b
            vz_pred = vz + a * dt
            h_pred = h + vz * dt + 0.5 * a * dt * dt
            last_a = a
            last_t = t
            h, vz = h_pred, vz_pred
            out.append((t, h, vz, b, 0))
        else:
            a = last_a
            vz_pred = vz + a * dt
            h_pred = h + vz * dt + 0.5 * a * dt * dt
            r = v - h_pred
            db = -kb * r
            if db > b_rate:
                db = b_rate
                ratel += 1
            if db < -b_rate:
                db = -b_rate
                ratel += 1
            b += db
            if b > b_limit:
                b = b_limit
                sat += 1
            if b < -b_limit:
                b = -b_limit
                sat += 1
            h = h_pred + kh * r
            vz = vz_pred + kv * r
            last_t = t
            out.append((t, h, vz, b, 1))
    return out, sat, ratel


def metric(est, a, b):
    z = [x for x in est if a <= x[0] <= b]
    if not z:
        return (0, 0, 0, 0, None)
    peak = max(abs(x[2]) for x in z)
    frac = sum(1 for x in z if abs(x[2]) > 0.4) / len(z)
    drift = max(abs(x[1] - z[0][1]) for x in z)
    post = [x for x in est if x[0] >= BIAS_T1]
    rev = max((-x[2] for x in post), default=0.0)
    rec = None
    t0 = None
    for x in post:
        if abs(x[2]) < 0.4:
            t0 = x[0] if t0 is None else t0
            if x[0] - t0 >= 1.0:
                rec = t0 - BIAS_T1
                break
        else:
            t0 = None
    return peak, frac, drift, rev, rec


def azs1(path):
    b = path.read_bytes()
    n = struct.unpack_from("<I", b, 4)[0]
    sums = struct.unpack_from("<4i", b, 16)
    head, count = struct.unpack_from("<HH", b, 48)
    ring = []
    for k in range(count):
        idx = (head - count + k) % 64
        tick, raw, pre, post, az = struct.unpack_from("<Ihhhh", b, 0x44 + idx * 12)
        ring.append(az / 1000.0)
    return sums[3] / n / 1000.0, ring


def main():
    met = []
    az0, hb0 = base.load_vf(ROOT / "data/logs/vf_20261126_201410.csv")
    hb0 = [(t, h) for t, h in hb0 if t <= 20]
    az0 = [(i * 0.005, 0.0) for i in range(4000)]
    idle_mean, idle_ring = azs1(ROOT / "data/archive/az_sample_20261127/azs1_idle_base_060.bin")
    motor_mean, _ = azs1(ROOT / "data/archive/az_sample_20261127/azs1_motor_base_190.bin")
    vib = [x - sum(idle_ring) / len(idle_ring) for x in idle_ring]
    sets = [("slow", 0.10, 0.5, 0.002),
            ("mid", 0.20, 1.0, 0.010),
            ("fast", 0.30, 2.0, 0.030)]
    cases = []
    for name, off in (("none", 0), ("vib", 0), ("offset", BIAS),
                      ("offset_vib", BIAS), ("idle_mean", idle_mean),
                      ("motor_mean", motor_mean)):
        az = []
        for i in range(4000):
            t = i * .005
            a = vib[i % len(vib)] if name in ("vib", "offset_vib") else 0.0
            if off and BIAS_T0 <= t < BIAS_T1:
                a += off
            az.append((t, a))
        cases.append((name, az))
    for name, az in cases:
        h0 = hb0[0][1]
        pb = [(x[0], x[1], x[2]) for x in base.pure_baro(az, hb0, 5)]
        vf = base.run_vf(az, hb0, h0)
        vf = [(x[0], x[2], x[3]) for x in vf if x[1] == "AZ"]
        ts = two_stage_fixed(az, hb0, h0)
        for est_name, est in (("k3baro", pb), ("vf", vf), ("two", ts)):
            m = metric(est, BIAS_T0, BIAS_T1)
            met.append([name, est_name, *m])
        for sname, kh, kv, kb in sets:
            est, sat, ratel = three_stage(az, hb0, h0, kh, kv, kb, 4.0, 0.5)
            m = metric(est, BIAS_T0, BIAS_T1)
            met.append([name, "three_" + sname, *m, sat, ratel,
                        est[-1][3]])
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "estimator", "peak_vz", "frac_gt_0.4",
                    "max_drift", "reverse_peak", "recover_hold1s",
                    "b_sat", "b_rate", "b_end"])
        w.writerows(met)
    # 对照图：+3.313 五秒。
    az = dict(cases)["offset"]
    h0 = hb0[0][1]
    vf = base.run_vf(az, hb0, h0)
    vf = [(x[0], x[2], x[3]) for x in vf if x[1] == "AZ"]
    ts = two_stage_fixed(az, hb0, h0)
    tr, _, _ = three_stage(az, hb0, h0, *sets[1][1:], 4.0, 0.5)
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot([x[0] for x in vf], [x[2] for x in vf], label="VerticalFilter")
    ax[0].plot([x[0] for x in ts], [x[2] for x in ts], label="two-stage")
    ax[0].plot([x[0] for x in tr], [x[2] for x in tr], label="three-stage")
    ax[0].set_ylabel("vz (m/s)"); ax[0].grid(); ax[0].legend()
    ax[1].plot([x[0] for x in vf], [x[1] for x in vf])
    ax[1].plot([x[0] for x in ts], [x[1] for x in ts])
    ax[1].plot([x[0] for x in tr], [x[1] for x in tr])
    ax[1].set_ylabel("h (m)"); ax[1].grid()
    ax[2].plot([x[0] for x in tr], [x[3] for x in tr])
    ax[2].set_ylabel("b (m/s2)"); ax[2].set_xlabel("t (s)"); ax[2].grid()
    fig.tight_layout(); fig.savefig(FIG, dpi=130)
    print("csv", OUT, "fig", FIG)


if __name__ == "__main__":
    main()
