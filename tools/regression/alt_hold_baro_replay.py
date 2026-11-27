#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真实 AltHold_Update 的 4 Hz 气压源 K3 主机回放。"""
import csv
import math
import os
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(r"E:\泡沫纸飞机\code")
CLI = ROOT / "tools" / "regression" / "alt_hold_replay_cli.c"
ALT = ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" / "Robin_24G_Car" / "flight" / "AltHold.c"
OUT = ROOT / "data" / "logs" / "althold_baro_replay.csv"
Q16 = 65536
TICK = 24000000
DT = 0.005
MANUAL = -53


def load_hb(name, a=0.0, b=20.0):
    p = ROOT / "data" / "logs" / name
    rows = list(csv.DictReader(open(p, encoding="utf-8-sig")))
    return [(float(r["rel_s"]), float(r["hb_m"])) for r in rows
            if r["kind"] == "HBV" and a <= float(r["rel_s"]) <= b]


def slope(z):
    n = len(z)
    if n < 2:
        return 0.0
    mt = sum(x[0] for x in z) / n
    mh = sum(x[1] for x in z) / n
    den = sum((x[0] - mt) ** 2 for x in z)
    return sum((x[0] - mt) * (x[1] - mh) for x in z) / den if den else 0.0


def estimator(hb_events, t):
    z = [x for x in hb_events if x[0] <= t][-8:]
    if not z:
        return 0.0, 0.0, 999.0
    return z[-1][1], slope(z), t - z[-1][0]


def compile_cli():
    exe = Path(tempfile.mkdtemp(prefix="ah_")) / "ah.exe"
    cmd = ["gcc", "-std=c99", "-O2", "-DFLIGHT_HOST_TEST=1", "-DC_FLIGHT_BARO_EN=1",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'common'}",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'demo' / 'vendor' / 'Robin_24G_Car' / 'flight'}",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'demo' / 'vendor' / 'Robin_24G_Car' / 'flight' / 'estimation'}",
           str(CLI), str(ALT), "-o", str(exe)]
    subprocess.run(cmd, check=True)
    return exe


def run_scenario(exe, name, hb, key_t, drop=None, manual=MANUAL):
    lines = []
    prev_pwm = None
    for i in range(int(20.0 / DT)):
        t = i * DT
        h, vz, age = estimator(hb, t)
        alt = 1 if age <= 1.0 else 0
        key = 1 if abs(t - key_t) < DT * 0.5 else 0
        lines.append((round(t * TICK), key, 1, 1, alt,
                      round(h * Q16), round(vz * Q16), manual))
    fd, namef = tempfile.mkstemp(suffix=".csv")
    os.close(fd)
    p = Path(namef)
    with p.open("w") as f:
        for r in lines:
            f.write(",".join(str(x) for x in r) + "\n")
    out = subprocess.run([str(exe), str(p)], check=True, text=True, capture_output=True)
    p.unlink()
    rows = list(csv.DictReader(out.stdout.splitlines()))
    # 用基线手动映射近似混控前 PWM，只用于首拍对比。
    res = []
    for i, r in enumerate(rows):
        outv = int(r["out"])
        pwm = max(60, min(330, 190 + outv * 140 // 307))
        res.append({"scenario": name, "t": i * DT, "key": int(r["key"]),
                    "h": int(r["h"]) / Q16, "vz": int(r["vz"]) / Q16,
                    "trim": int(r["trim"]), "out": outv, "pwm": pwm,
                    "mode": int(r["mode"]), "alt": int(r["alt"]),
                    "exit": int(r["exit"])})
        prev_pwm = pwm
    return res


def main():
    exe = compile_cli()
    static = load_hb("vf_20261126_201410.csv")
    motor = load_hb("vf_20261126_200720.csv")
    t0 = motor[0][0]
    motor = [(t - t0, h + 0.15 * math.sin(2 * math.pi * 1.0 * (t - t0)))
             for t, h in motor]
    climb = []
    for i in range(0, 80):
        t = i * 0.25
        h = 0.0 if t < 4 else (max(-0.735, -(t - 4) / 5 * 0.735) if t < 9 else -0.735)
        climb.append((t, h))
    cases = [
        ("static", static, 5.0, None),
        ("motor", motor, 5.0, None),
        ("climb", climb, 3.0, None),
        ("dropout", static, 5.0, (10.0, 12.0)),
    ]
    all_rows = []
    for name, hb, key, drop in cases:
        if drop:
            hb = [x for x in hb if not (drop[0] <= x[0] <= drop[1])]
        rows = run_scenario(exe, name, hb, key, drop)
        all_rows.extend(rows)
        keyrow = next((r for r in rows if r["key"]), None)
        prev = rows[rows.index(keyrow) - 1] if keyrow and rows.index(keyrow) else None
        if keyrow and prev:
            print("%s: key first pwm %d -> %d, dtrim=%+d" %
                  (name, prev["pwm"], keyrow["pwm"], keyrow["trim"]))
        if name == "static":
            sat = sum(1 for r in rows if r["mode"] == 1 and abs(r["trim"]) >= 40)
            active = sum(1 for r in rows if r["mode"] == 1)
            print("static: sat %d/%d (%.1f%%)" % (sat, active, 100 * sat / max(1, active)))
        if name == "dropout":
            inv = next((r["t"] for r in rows if r["t"] > key and r["alt"] == 0), None)
            rec = next((r["t"] for r in rows if inv is not None
                        and r["t"] >= inv and r["mode"] == 0), None)
            if inv is not None and rec is not None:
                print("dropout: invalid at %.2f s, manual at %.2f s (%.2f s later)" %
                      (inv, rec, rec - inv))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    print("csv=", OUT)


if __name__ == "__main__":
    main()
