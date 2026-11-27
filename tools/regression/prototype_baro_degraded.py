#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""4 Hz 气压主导降级原型：按原始 tick/HB 序号交错回放。"""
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


def load_hb():
    rows = list(csv.DictReader(open(SRC, encoding="utf-8-sig")))
    return [(float(r["rel_s"]), float(r["hb_m"]), int(r["seq"]))
            for r in rows
            if r["kind"] == "HBV" and T0 <= float(r["rel_s"]) <= T1]


def run_original(hb, exe):
    events = []
    for i in range(int((T1 - T0) * 200)):
        t = T0 + i * 0.005
        az = BIAS if t < BIAS_END else 0.0
        tick = round(t * 24000000)
        events.append((tick, 0, "AZ", round(az * Q16), 0))
    for t, h, seq in hb:
        events.append((round(t * 24000000), 1, "HB", round(h * Q16), seq))
    events.sort(key=lambda e: (e[0], e[1]))
    h0 = round(hb[0][1] * Q16)
    fd, name = tempfile.mkstemp(suffix=".csv")
    os.close(fd)
    p = Path(name)
    with p.open("w") as f:
        for tick, _, kind, val, seq in events:
            f.write(f"{tick},{kind},{val},0,{seq},1\n")
    out = subprocess.run([str(exe), "14497", "3619", str(h0), str(p)],
                         check=True, text=True, capture_output=True)
    p.unlink()
    rows = list(csv.DictReader(out.stdout.splitlines()))
    return [(int(r["tick"]) / 24000000.0, r["kind"],
             int(r["hA_q16"]) / Q16, int(r["vzA_q16"]) / Q16,
             int(r["seq"]), int(r["validA"])) for r in rows]


def regression(hb):
    out = []
    for i, (t, h, seq) in enumerate(hb):
        z = hb[max(0, i - 7):i + 1]
        n = len(z)
        if n < 2:
            out.append((t, h, 0.0))
            continue
        mt = sum(x[0] for x in z) / n
        mh = sum(x[1] for x in z) / n
        den = sum((x[0] - mt) ** 2 for x in z)
        vz = sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0
        out.append((t, h, vz))
    return out


def at(rows, t):
    z = [r for r in rows if r[0] <= t]
    return z[-1] if z else rows[0]


def stats(orig, proto, a, b):
    oh = [r for r in orig if r[1] == "AZ" and a <= r[0] <= b]
    ph = [r for r in proto if a <= r[0] <= b]
    ovz = [r[3] for r in oh]
    pvz = [r[2] for r in ph]
    return (oh[0][2], oh[-1][2], max(abs(x) for x in ovz),
            ph[0][1], ph[-1][1], max(abs(x) for x in pvz))


def main():
    hb = load_hb()
    exe = Path(tempfile.mkdtemp(prefix="baro_deg_")) / "vf.exe"
    base.compile_cli(exe)
    orig = run_original(hb, exe)
    proto = regression(hb)
    hb_rows = [r for r in orig if r[1] == "HB" and r[5] == 1]
    hb_count = len({r[4] for r in hb_rows})
    print("HB samples=%d applied=%d bias=%.3f" % (len(hb), hb_count, BIAS))

    for label, a, b in (("bias", 5.0, 10.0), ("recover", 10.0, 15.0)):
        o = stats(orig, proto, a, b)
        print("%s: orig h %.3f->%.3f vzpk %.3f | proto h %.3f->%.3f vzpk %.3f" %
              (label, o[0], o[1], o[2], o[3], o[4], o[5]))

    for sw in (5.0, 6.0):
        o = at(orig, sw)
        p = next((x for x in proto if x[0] >= sw), proto[-1])
        end = next((x for x in proto if x[0] >= sw + 5.0), proto[-1])
        pvz = [x[2] for x in proto if sw <= x[0] <= sw + 5.0]
        print("switch %.1f: h %.3f->%.3f jump=%+.3f vz %.3f->%.3f jump=%+.3f "
              "next5 vzpk=%.3f h5=%.3f" %
              (sw, o[2], p[1], p[1] - o[2], o[3], p[2], p[2] - o[3],
               max(abs(x) for x in pvz), end[1]))


if __name__ == "__main__":
    main()
