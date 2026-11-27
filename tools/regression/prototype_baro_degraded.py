#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""气压主导降级：原始 tick、预装 8 条 HB、硬切与平滑交接。"""
import csv
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import replay_vertical_filter as base  # noqa: E402

SRC = ROOT / "data" / "logs" / "vf_20261126_201410.csv"
Q16 = 65536
BIAS = 3.313
T0, T1 = 5.0, 20.0
BIAS_END = 10.0
TAU = 0.5


def load_hb():
    rows = list(csv.DictReader(open(SRC, encoding="utf-8-sig")))
    out = []
    for r in rows:
        if r["kind"] != "HBV":
            continue
        t = float(r["rel_s"])
        if 0.0 <= t <= T1:
            out.append((t, float(r["hb_m"]), int(r["seq"]), int(r["tick"])))
    return out


def slope(z):
    n = len(z)
    if n < 2:
        return z[-1][1] if z else 0.0
    mt = sum(x[0] for x in z) / n
    mh = sum(x[1] for x in z) / n
    den = sum((x[0] - mt) ** 2 for x in z)
    return sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0.0


def baro_at(hb, s):
    z = [x for x in hb if x[0] <= s]
    z = z[-8:]
    return z[-1][1], slope(z)


def run_original(hb, exe):
    base_tick = next(x[3] for x in hb if x[0] >= T0)
    events = []
    for i in range(int((T1 - T0) * 200)):
        t = T0 + i * 0.005
        az = BIAS if t < BIAS_END else 0.0
        tick = base_tick + round((t - T0) * 24000000) & 0xFFFFFFFF
        events.append((tick, 0, "AZ", round(az * Q16), 0, t))
    for t, h, seq, tick in hb:
        if T0 <= t <= T1:
            events.append((tick, 1, "HB", round(h * Q16), seq, t))
    events.sort(key=lambda e: (e[0], e[1]))
    h0 = round(next(x[1] for x in hb if x[0] >= T0) * Q16)
    fd, name = tempfile.mkstemp(suffix=".csv")
    os.close(fd)
    p = Path(name)
    with p.open("w") as f:
        for tick, _, kind, val, seq, _ in events:
            f.write(f"{tick},{kind},{val},0,{seq},1\n")
    out = subprocess.run([str(exe), "14497", "3619", str(h0), str(p)],
                         check=True, text=True, capture_output=True)
    p.unlink()
    rows = list(csv.DictReader(out.stdout.splitlines()))
    base_tick = events[0][0]
    return [(int(r["tick"]), (int(r["tick"]) - base_tick) / 24000000.0 + T0,
             r["kind"], int(r["hA_q16"]) / Q16, int(r["vzA_q16"]) / Q16,
             int(r["seq"]), int(r["validA"])) for r in rows]


def original_at(rows, t):
    z = [r for r in rows if r[1] <= t and r[2] == "AZ"]
    return z[-1] if z else rows[0]


def smooth_after(rows, hb, s):
    """切换后保留切换前 h/vz，并按 tau 过渡到气压估计。"""
    o = original_at(rows, s)
    h, vz = o[3], o[4]
    out = []
    last_hb = [x for x in hb if x[0] <= s][-1]
    hb_next = [x for x in hb if x[0] > s]
    target_h, target_vz = last_hb[1], slope([x for x in hb if x[0] <= s][-8:])
    for t in [s + i * 0.05 for i in range(1, 101)]:
        while hb_next and hb_next[0][0] <= t:
            x = hb_next.pop(0)
            last_hb = x
            target_h = x[1]
            target_vz = slope([y for y in hb if y[0] <= x[0]][-8:])
        a = 1.0 - math.exp(-(t - s) / TAU)
        h = o[3] + (target_h - o[3]) * a
        vz = o[4] + (target_vz - o[4]) * a
        out.append((t, h, vz))
    return out, o


def main():
    hb = load_hb()
    exe = Path(tempfile.mkdtemp(prefix="baro_deg_")) / "vf.exe"
    base.compile_cli(exe)
    orig = run_original(hb, exe)
    hb_rows = [r for r in orig if r[2] == "HB" and r[6] == 1]
    print("HB samples=%d applied=%d bias=%.3f" % (len(hb), len({r[5] for r in hb_rows}), BIAS))
    for sw in (5.0, 6.0):
        # 预装切换前已经到达的最后 8 条 HB。
        bh, bv = baro_at(hb, sw)
        o = original_at(orig, sw)
        print("switch %.1f: orig h/vz %.3f/%.3f baro h/vz %.3f/%.3f" %
              (sw, o[3], o[4], bh, bv))
        print("  hard jump: dh=%+.3f dv=%+.3f" %
              (bh - o[3], bv - o[4]))
        sm, o = smooth_after(orig, hb, sw)
        sm[0] = (sw, o[3], o[4])
        print("  smooth jump: dh=%+.3f dv=%+.3f" %
              (sm[0][1] - o[3], sm[0][2] - o[4]))
        hard = [(x[0], x[1], slope([y for y in hb if y[0] <= x[0]][-8:]))
                for x in hb if sw <= x[0] <= sw + 5.0]
        for label, traj in (("hard", hard), ("smooth", sm)):
            vals = [x[2] for x in traj if x[0] <= sw + 5.0]
            rec = next((x[0] - sw for x in traj if abs(x[2]) < 0.2), None)
            print("  %-6s peak|vz|=%.3f end h=%.3f t(|vz|<0.2)=%s" %
                  (label, max(abs(x) for x in vals), traj[-1][1],
                   "%.2fs" % rec if rec is not None else ">5s"))
            print("  %-6s trace:" % label,
                  " ".join("%.2f:%.2f/%.2f" % x for x in traj[::max(1, len(traj)//8)]))
    print("stats 5-10 / 10-15 (5-10 bias, 10-15 recovery)")
    for a, b in ((5.0, 10.0), (10.0, 15.0)):
        z = [r for r in orig if r[2] == "AZ" and a <= r[1] <= b]
        p = [(x[0], x[1], slope([y for y in hb if y[0] <= x[0]][-8:]))
             for x in hb if a <= x[0] <= b]
        print("  %.0f-%.0f orig h %.3f->%.3f vzpk %.3f | baro h %.3f->%.3f vzpk %.3f" %
              (a, b, z[0][3], z[-1][3], max(abs(r[4]) for r in z),
               p[0][1], p[-1][1], max(abs(x[2]) for x in p)))


if __name__ == "__main__":
    main()
