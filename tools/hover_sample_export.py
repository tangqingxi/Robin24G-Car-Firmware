#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""解析 BDT 悬停采样块并输出 CSV/基础 PWM 统计。"""
import argparse
import csv
import re
import struct
import statistics

MAGIC = 0x48534D50


def load_bytes(path):
    data = bytearray()
    text = open(path, "r", encoding="utf-8", errors="ignore").read()
    for line in text.splitlines():
        m = re.search(r":\s*((?:[0-9A-Fa-f]{2}\s*)+)", line)
        if m:
            data.extend(int(x, 16) for x in m.group(1).split())
            continue
        if re.fullmatch(r"\s*(?:[0-9A-Fa-f]{2}\s*)+\s*", line):
            data.extend(int(x, 16) for x in line.split())
    return bytes(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--end", type=float, default=25.0)
    ap.add_argument("--csv", default="hover_sample.csv")
    a = ap.parse_args()
    b = load_bytes(a.dump)
    if len(b) < 12:
        raise SystemExit("dump too short")
    magic = struct.unpack_from("<I", b, 0)[0]
    if magic != MAGIC:
        raise SystemExit("bad magic: 0x%08X" % magic)
    head, count = struct.unpack_from("<HH", b, 4)
    if count > 128:
        raise SystemExit("bad count")
    rows = []
    for n in range(count):
        idx = (head - count + n) % 128
        tick, fb, pwm = struct.unpack_from("<IhH", b, 12 + idx * 8)
        rows.append((tick, fb, pwm))
    if not rows:
        raise SystemExit("no samples")
    t0 = rows[0][0]
    out = []
    for tick, fb, pwm in rows:
        rel = (tick - t0) / 24000000.0
        if a.start <= rel <= a.end:
            out.append((tick, rel, fb, pwm))
    with open(a.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["tick", "rel_s", "fb", "base_pwm"])
        w.writerows(out)
    pwm = [r[3] for r in out]
    if pwm:
        print("samples=%d median=%d min=%d max=%d range=%d"
              % (len(pwm), int(statistics.median(pwm)), min(pwm), max(pwm),
                 max(pwm) - min(pwm)))
    print("csv=%s" % a.csv)


if __name__ == "__main__":
    main()
