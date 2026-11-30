#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两级互补滤波离线数值回放：纯气压、原 VerticalFilter、老师两级互补。"""
import csv
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(r"E:\泡沫纸飞机\code")
sys.path.insert(0, str(ROOT / "tools" / "regression"))
import replay_vertical_filter as base  # noqa: E402

Q16 = 65536
KH = 14497
KV = 3619
BIAS = 3.313
BIAS_T0, BIAS_T1 = 5.0, 10.0
OUT = ROOT / "data" / "logs" / "two_stage_replay_metrics.csv"
FIG = ROOT / "data" / "logs" / "two_stage_replay.png"


def slope(hb, n, t):
    z = [x for x in hb if x[0] <= t][-n:]
    if len(z) < 2:
        return 0.0
    mt = sum(x[0] for x in z) / len(z)
    mh = sum(x[1] for x in z) / len(z)
    den = sum((x[0] - mt) ** 2 for x in z)
    return sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0.0


def load_vf(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    hb = [(float(r["rel_s"]), float(r["hb_m"])) for r in rows if r["kind"] == "HBV"]
    az = [(float(r["rel_s"]), float(r["az_mps2"])) for r in rows
          if r["kind"] == "VF" and r.get("az_mps2")]
    return az, hb


def load_azhb(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    az = [(float(r["rel_s"]), float(r["value"]) / 1000.0)
          for r in rows if r["kind"] == "AZ" and r["valid"] == "1"]
    hb = [(float(r["rel_s"]), float(r["value"]) / 1000.0)
          for r in rows if r["kind"] == "HB" and r["valid"] == "1"]
    return az, hb


def run_vf(az, hb, h0):
    ev = []
    for t, a in az:
        ev.append((round(t * 24000000), 0, "AZ", round(a * Q16), 0))
    for i, (t, h) in enumerate(hb):
        ev.append((round(t * 24000000), 1, "HB", round(h * Q16), i + 1))
    ev.sort(key=lambda x: (x[0], x[1]))
    fd, name = tempfile.mkstemp(suffix=".csv")
    import os
    os.close(fd)
    p = Path(name)
    with p.open("w") as f:
        for tick, _, kind, val, seq in ev:
            f.write(f"{tick},{kind},{val},0,{seq},1\n")
    exe = Path(tempfile.mkdtemp(prefix="vf_")) / "vf.exe"
    base.compile_cli(exe)
    out = subprocess.run([str(exe), str(KH), str(KV), str(round(h0 * Q16)), str(p)],
                         check=True, text=True, capture_output=True)
    p.unlink()
    rows = list(csv.DictReader(out.stdout.splitlines()))
    t0 = min(int(r["tick"]) for r in rows)
    res = []
    for r in rows:
        res.append((int(r["tick"]) / 24000000.0, r["kind"],
                    int(r["hA_q16"]) / Q16, int(r["vzA_q16"]) / Q16))
    return res


def pure_baro(az, hb, n):
    out = []
    for t, _ in az:
        z = [x for x in hb if x[0] <= t]
        h = z[-1][1] if z else hb[0][1]
        out.append((t, h, slope(hb, n, t)))
    return out


def two_stage(az, hb, h0, wv, wh, n):
    ev = [(t, 0, a) for t, a in az] + [(t, 1, h) for t, h in hb]
    ev.sort(key=lambda x: (x[0], x[1]))
    h, vz = h0, 0.0
    out = []
    last_az = az[0][0] if az else 0.0
    for t, kind, v in ev:
        if kind == 0:
            dt = max(0.0, t - last_az)
            last_az = t
            vz_pred = vz + v * dt
            h_pred = h + (vz + vz_pred) * 0.5 * dt
            out.append((t, h, vz_pred, 0))
            h, vz = h_pred, vz_pred
        else:
            vb = slope(hb, n, t)
            out.append((t, h, vz, 1))
            h = (1 - wh) * h + wh * v
            vz = (1 - wv) * vz + wv * vb
    return out


def fixed_metrics(res, t1=20.0):
    vals = [(t, h, vz) for t, h, vz, *_ in res]
    peak = max(abs(v) for _, _, v in vals)
    frac = sum(1 for _, _, v in vals if abs(v) > 0.4) / len(vals)
    drift = max(abs(h - vals[0][1]) for _, h, _ in vals)
    post = [v for t, _, v in vals if t >= BIAS_T1]
    rev = max((-v for v in post), default=0.0)
    rec = next((t - BIAS_T1 for t, _, v in vals
                if t >= BIAS_T1 and abs(v) < 0.1), None)
    return peak, frac, drift, rev, rec


def main():
    met = []
    static_az, static_hb = load_vf(ROOT / "data/logs/vf_20261126_201410.csv")
    static_hb = [(t, h) for t, h in static_hb if t <= 20]
    static_az = [(i * 0.005, 0.0) for i in range(4000)]

    # AZS1 两档统计与振动波形。
    def azs1(path):
        b = path.read_bytes()
        n = struct.unpack_from("<I", b, 4)[0]
        sums = struct.unpack_from("<4i", b, 16)
        head, count = struct.unpack_from("<HH", b, 48)
        ring = []
        for k in range(count):
            idx = (head - count + k) % 64
            tick, raw, pre, post, az = struct.unpack_from("<Ihhhh", b, 0x44 + idx * 12)
            ring.append(float(az))
        return sums[3] / n / 1000.0, [x / 1000.0 for x in ring]

    idle_mean, idle_ring = azs1(ROOT / "data/archive/az_sample_20261127/azs1_idle_base_060.bin")
    motor_mean, motor_ring = azs1(ROOT / "data/archive/az_sample_20261127/azs1_motor_base_190.bin")
    vib = [x - sum(idle_ring) / len(idle_ring) for x in idle_ring]

    scenarios = []
    for name, off, use_vib in (("none", 0.0, False), ("zero_mean_vib", 0.0, True),
                               ("offset", BIAS, False), ("offset_vib", BIAS, True),
                               ("idle_mean", idle_mean, False),
                               ("motor_mean", motor_mean, False)):
        az = []
        for i in range(4000):
            t = i * 0.005
            a = vib[i % len(vib)] if use_vib else 0.0
            if off and BIAS_T0 <= t < BIAS_T1:
                a += off
            az.append((t, a))
        scenarios.append((name, az))

    # 参数扫描记录，固定机身先选静态。
    scan = []
    for name, az in scenarios:
        h0 = static_hb[0][1]
        # 纯气压
        for n in (3, 5, 8):
            r = [(t, h, v, 0) for t, h, v in pure_baro(az, static_hb, n)]
            m = fixed_metrics(r)
            scan.append((name, "baro", n, 0, 0, *m))
        for n in (3, 5, 8):
            vf = run_vf([(t, a) for t, a in az], static_hb, h0)
            vf = [(t, h, v, 0) for t, kind, h, v in vf if kind == "AZ"]
            m = fixed_metrics(vf)
            scan.append((name, "vf", n, 0, 0, *m))
        for wv in (0.70, 0.85, 0.95):
            for wh in (0.70, 0.85, 0.95):
                for n in (3, 5, 8):
                    r = two_stage(az, static_hb, h0, wv, wh, n)
                    m = fixed_metrics(r)
                    scan.append((name, "two", n, wv, wh, *m))
    # 选静态综合误差最小的两级参数。
    twos = [x for x in scan if x[1] == "two" and x[0] == "none"]
    best = min(twos, key=lambda x: x[5] + x[7])
    bwv, bwh, bn = best[3], best[4], best[2]
    print("best two-stage:", bwv, bwh, bn)
    for x in scan:
        met.append(x)
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "estimator", "n", "wv", "wh",
                    "peak_vz", "frac_gt_0.4", "max_drift", "reverse_peak", "recover_s"])
        w.writerows(met)

    # 对照图：固定偏移 +3.313。
    az_off = dict(scenarios)["offset"]
    h0 = static_hb[0][1]
    vf = run_vf(az_off, static_hb, h0)
    vf = [(t, h, v) for t, k, h, v in vf if k == "AZ"]
    pb = pure_baro(az_off, static_hb, 5)
    ts = two_stage(az_off, static_hb, h0, bwv, bwh, bn)
    fig, ax = plt.subplots(2, 1, figsize=(9, 6))
    ax[0].plot([x[0] for x in vf], [x[2] for x in vf], label="VerticalFilter")
    ax[0].plot([x[0] for x in ts], [x[2] for x in ts], label="two-stage")
    ax[0].plot([x[0] for x in pb], [x[2] for x in pb], label="baro")
    ax[0].set_ylabel("vz (m/s)"); ax[0].grid(); ax[0].legend()
    ax[1].plot([x[0] for x in vf], [x[1] for x in vf], label="VerticalFilter")
    ax[1].plot([x[0] for x in ts], [x[1] for x in ts], label="two-stage")
    ax[1].plot([x[0] for x in pb], [x[1] for x in pb], label="baro")
    ax[1].set_ylabel("h (m)"); ax[1].set_xlabel("t (s)"); ax[1].grid(); ax[1].legend()
    fig.tight_layout(); fig.savefig(FIG, dpi=130)
    print("CSV", OUT, "FIG", FIG)


if __name__ == "__main__":
    main()
