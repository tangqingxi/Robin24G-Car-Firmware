#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""4 Hz 气压主导降级原型：原 VerticalFilter 对比不注入 AZ 的方案。"""
import csv
import math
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
BIAS_END = T0 + 5.0


def load_hb():
    rows = list(csv.DictReader(open(SRC, encoding="utf-8-sig")))
    hb = [(float(r["rel_s"]), float(r["hb_m"])) for r in rows
          if r["kind"] == "HBV" and T0 <= float(r["rel_s"]) <= T1]
    return hb


def run_original(hb, exe):
    events = []
    # 200 Hz 合成 AZ：偏置窗内 +3.313 m/s²，其余为 0。
    for i in range(int((T1 - T0) * 200)):
        t = T0 + i * 0.005
        az = BIAS if t < BIAS_END else 0.0
        events.append((round(t * 24000000), "AZ", round(az * Q16),
                       round(t * 24000000), 0))
    for i, (t, h) in enumerate(hb):
        events.append((round(t * 24000000), "HB", round(h * Q16),
                       round(t * 24000000), i + 1))
    h0 = round(hb[0][1] * Q16)
    fd, name = tempfile.mkstemp(suffix=".csv")
    import os
    os.close(fd)
    p = Path(name)
    with p.open("w") as f:
        for tick, kind, val, seq, _ in events:
            if kind == "AZ":
                f.write(f"{tick},AZ,{val},0,{seq},1\n")
            else:
                f.write(f"{tick},HB,{val},0,{seq},1\n")
    out = subprocess.run([str(exe), "14497", "3619", str(h0), str(p)],
                         check=True, text=True, capture_output=True)
    p.unlink()
    rows = list(csv.DictReader(out.stdout.splitlines()))
    res = []
    for r in rows:
        res.append((int(r["tick"]) / 24000000.0, r["kind"],
                    int(r["hA_q16"]) / Q16, int(r["vzA_q16"]) / Q16))
    return res


def prototype(hb):
    out = []
    for i, (t, h) in enumerate(hb):
        z = hb[max(0, i - 7):i + 1]  # 最近 8 个带时间戳 HB
        n = len(z)
        if n >= 2:
            mt = sum(x[0] for x in z) / n
            mh = sum(x[1] for x in z) / n
            den = sum((x[0] - mt) ** 2 for x in z)
            vz = sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0
        else:
            vz = 0.0
        out.append((t, h, vz))
    return out


def metrics(orig, proto, hb):
    def orig_at(t):
        z = [x for x in orig if x[1] == "AZ" and x[0] <= t]
        return z[-1] if z else None
    h0 = hb[0][1]
    o5 = orig_at(T0); o10 = orig_at(BIAS_END); o15 = orig_at(T1)
    print("original h/vz at 5,10,20: %.3f/%.3f %.3f/%.3f %.3f/%.3f" %
          (o5[2], o5[3], o10[2], o10[3], o15[2], o15[3]))
    print("original dH during bias: %.3f m" % (o10[2] - o5[2]))
    print("prototype h start/end: %.3f/%.3f dH=%.3f" %
          (proto[0][1], proto[-1][1], proto[-1][1] - proto[0][1]))
    ovz = [x[3] for x in orig if x[1] == "AZ" and T0 <= x[0] < BIAS_END]
    pvz = [x[2] for x in proto if T0 <= x[0] < BIAS_END]
    print("original peak|vz|=%.3f prototype peak|vz|=%.3f" %
          (max(abs(x) for x in ovz), max(abs(x) for x in pvz)))
    rvz = [x[3] for x in orig if x[1] == "AZ" and BIAS_END <= x[0] <= T1]
    print("original recovery peak|vz|=%.3f" % max(abs(x) for x in rvz))


def main():
    hb = load_hb()
    exe_dir = Path(tempfile.mkdtemp(prefix="baro_deg_"))
    exe = exe_dir / "vf.exe"
    base.compile_cli(exe)
    orig = run_original(hb, exe)
    proto = prototype(hb)
    print("samples HB=%d bias=%.3f m/s2" % (len(hb), BIAS))
    metrics(orig, proto, hb)


if __name__ == "__main__":
    main()
