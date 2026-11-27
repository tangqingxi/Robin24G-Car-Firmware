#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""解析无桨 AZ 采样块：固定统计 + 按时间顺序的触发环。"""
import argparse
import csv
import re
import struct

MAGIC = 0x415A5331
RING = 64
CH = ["raw_z_lsb", "pre_lpf_z_mg", "post_lpf_z_mg", "az_debias_mm_s2"]


def load(path):
    raw = open(path, "rb").read()
    if len(raw) >= 0x344 and struct.unpack_from("<I", raw, 0)[0] == MAGIC:
        return raw
    data = bytearray()
    text = raw.decode("utf-8", errors="ignore")
    for line in text.splitlines():
        m = re.search(r":\s*((?:[0-9A-Fa-f]{2}\s*)+)", line)
        if m:
            data.extend(int(x, 16) for x in m.group(1).split())
    return bytes(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--stats", default="az_fixed_stats.csv")
    ap.add_argument("--ring", default="az_ring.csv")
    a = ap.parse_args()
    b = load(a.dump)
    if len(b) < 0x344:
        raise SystemExit("dump too short: 0x%X" % len(b))
    if struct.unpack_from("<I", b, 0)[0] != MAGIC:
        raise SystemExit("bad magic")
    n = struct.unpack_from("<I", b, 4)[0]
    base_min, base_max, act_min, act_max = struct.unpack_from("<HHHH", b, 8)
    sums = struct.unpack_from("<4i", b, 16)
    mins = struct.unpack_from("<4h", b, 32)
    maxs = struct.unpack_from("<4h", b, 40)
    head, count, trig, frozen = struct.unpack_from("<HHHH", b, 48)
    trig_tick, valid, sat = struct.unpack_from("<III", b, 56)
    if count > RING:
        raise SystemExit("bad ring count")
    rows = []
    for i in range(4):
        rows.append([CH[i], n, sums[i] / n if n else 0,
                     mins[i], maxs[i], maxs[i] - mins[i]])
    with open(a.stats, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["channel", "n", "mean", "min", "max", "range"])
        w.writerows(rows)
    ring = []
    for k in range(count):
        idx = (head - count + k) % RING
        off = 0x44 + idx * 12
        tick, raw, pre, post, az = struct.unpack_from("<Ihhhh", b, off)
        ring.append([tick, raw, pre, post, az, 1 if idx == trig else 0])
    with open(a.ring, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["tick", "raw_z_lsb", "pre_lpf_z_mg",
                    "post_lpf_z_mg", "az_debias_mm_s2", "is_trigger"])
        w.writerows(ring)
    print("base_pwm=%d..%d actual_pwm=%d..%d" %
          (base_min, base_max, act_min, act_max))
    print("n=%d ring=%d trigger_pos=%d frozen=%d trigger_tick=%u valid=%u sat=%u" %
          (n, count, trig, frozen, trig_tick, valid, sat))
    print("stats=%s ring=%s" % (a.stats, a.ring))


if __name__ == "__main__":
    main()
