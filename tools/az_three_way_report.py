#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三种 AZ 方案回放汇总：冻结尖峰、静置假垂速、HB 高度对照。

对比原始值、3 点中值、自适应加权中值三种处理：
  - 原始 AZ 与中值 AZ 的单位为 mm/s²（1000 mm/s² = 1 m/s²）；
  - 由 AZ 对时间积分得到垂速，结果换算成 m/s；
  - HB 为气压高度，原始单位 mm，脚本内除以 1000 换算成 m。
输入为无桨采样块（环形缓冲）与 azhb 同步 CSV；输出每个场景的
AZ 峰值、积分速度峰值或静置漂移，供三种方案横向比较。
"""
import csv
import math
import statistics
from pathlib import Path

ROOT = Path(r"E:\泡沫纸飞机\code")
IDLE = ROOT / r"data\archive\az_sample_20261127\azs1_idle_base_060.bin"
MOTOR = ROOT / r"data\archive\az_sample_20261127\azs1_motor_base_190.bin"
SYNC = ROOT / r"data\logs\azhb_20261126_130906.csv"
OUT = ROOT / r"data\archive\az_sample_20261127\replay_summary.csv"


def median3(v):
    """取最近 3 个点的中值；不足 3 个点时取最后一点。"""
    return sorted(v[-3:])[1] if len(v) >= 3 else v[-1]


def scheme_values(vals, name):
    """按方案处理 AZ 序列（单位保持输入单位，mm/s²）。

    raw：原样；median：3 点中值；adaptive：在中值基础上乘权重 w。
    偏差超过 1200 mm/s²（1.2 m/s²）视为冲击，权重快速降到 0.15~；
    平稳时权重缓慢回升，最多到 1.0，以避免尖峰进入积分。
    """
    out, w = [], 1.0
    for v in vals:
        med = median3(vals[:len(out) + 1])
        if name == "raw":
            x = v
        elif name == "median":
            x = med
        else:
            x = med * w
            if abs(v - med) > 1200.0:
                w = max(0.15, w * 0.7)     # 冲击：抑制尖峰
            else:
                w = min(1.0, w * 1.05)     # 平稳：逐步恢复
        out.append(x)
    return out


def load_ring(path):
    import struct
    b = path.read_bytes()
    head, count = struct.unpack_from("<HH", b, 48)
    out = []
    # 环形缓冲从 0x44 开始，每条 12 字节；按时间顺序展开。
    for k in range(count):
        idx = (head - count + k) % 64
        tick, raw, pre, post, az = struct.unpack_from("<Ihhhh", b, 0x44 + idx * 12)
        out.append((tick, float(az)))
    return out


def short(rows, name):
    vals = scheme_values([x[1] for x in rows], name)
    v = 0.0
    for i in range(1, len(rows)):
        v += vals[i] * (rows[i][0] - rows[i - 1][0]) / 24000000.0
    return max(abs(x) for x in vals), abs(v) / 1000.0


def main():
    result = []
    for label, path in (("idle", IDLE), ("motor", MOTOR)):
        rows = load_ring(path)
        for name in ("raw", "median", "adaptive"):
            peak_az, peak_dv = short(rows, name)
            result.append([label, name, round(peak_az), round(peak_dv, 3)])
    sync = list(csv.DictReader(open(SYNC, encoding="utf-8-sig")))
    az = [(float(x["rel_s"]), float(x["value"]))
          for x in sync if x["kind"] == "AZ"]
    hb = [(float(x["rel_s"]), float(x["value"]) / 1000.0)
          for x in sync if x["kind"] == "HB" and x["valid"] == "1"]
    for name in ("raw", "median", "adaptive"):
        vals = scheme_values([x[1] for x in az], name)
        seg = [v for t, v in zip([x[0] for x in az], vals) if 46 <= t <= 53]
        v = 0.0
        prev = 46.0
        for t, x in zip([x[0] for x in az], vals):
            if 46 <= t <= 53:
                v += x * (t - prev)
                prev = t
        result.append(["static", name, round(statistics.mean(seg), 1),
                       round(statistics.pstdev(seg), 1), round(v / 1000.0, 3)])
    def hbm(a, b):
        x = [v for t, v in hb if a <= t <= b]
        return statistics.mean(x)
    g = hbm(46, 53)
    result.append(["hb", "table_delta", round(hbm(57, 68) - g, 3)])
    result.append(["hb", "return_delta", round(hbm(75, 90) - g, 3)])
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["set", "scheme", "value1", "value2", "value3"])
        w.writerows(result)
    for r in result:
        print(r)
    print("csv=", OUT)


if __name__ == "__main__":
    main()
