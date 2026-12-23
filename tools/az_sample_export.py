#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""解析无桨 AZ 采样块：固定统计 + 按时间顺序的触发环。

输入为固件导出的二进制块（或含十六进制转储的文本），小端布局：
  0x00: magic "AZS1" (0x415A5331)
  0x04: 统计样本数 n (u32)
  0x08: 基准 PWM 最小/最大、实际 PWM 最小/最大 (4×u16)
  0x10: 四个通道的累加和 (4×i32)，除以 n 即均值
  0x20: 四个通道的最小值 (4×i16)
  0x28: 四个通道的最大值 (4×i16)
  0x30: 环形缓冲 head、有效条数 count、触发位置 trig、冻结计数 frozen (4×u16)
  0x38: 触发时的 24 MHz tick、valid、饱和标志 (3×u32)
  0x44: 环形缓冲，共 64 条、每条 12 字节，按“最旧→最新”展开输出

四个通道依次为：
  raw_z_lsb          Z 轴加速度原始计数（2048 计数 = 1 g = 9.80665 m/s²）
  pre_lpf_z_mg       低通前的 Z 轴加速度（mg，1000 mg = 1 g）
  post_lpf_z_mg      低通后的 Z 轴加速度（mg）
  az_debias_mm_s2    去零偏后的 Z 轴加速度（mm/s²，1000 mm/s² = 1 m/s²）
"""
import argparse
import csv
import re
import struct

MAGIC = 0x415A5331   # 二进制块标识 "AZS1"
RING = 64            # 环形缓冲最大条数
# 4 个统计通道的名称，单位见模块说明
CH = ["raw_z_lsb", "pre_lpf_z_mg", "post_lpf_z_mg", "az_debias_mm_s2"]


def load(path):
    """读原始二进制；若非二进制格式，则从文本里的十六进制字节转储重建。"""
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
        # 均值由固件累加和除以样本数得到；range 为同一单位下的峰峰值
        rows.append([CH[i], n, sums[i] / n if n else 0,
                     mins[i], maxs[i], maxs[i] - mins[i]])
    with open(a.stats, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["channel", "n", "mean", "min", "max", "range"])
        w.writerows(rows)
    ring = []
    for k in range(count):
        # 从最旧一条开始展开：head 指向下一条写入位置
        idx = (head - count + k) % RING
        off = 0x44 + idx * 12
        # tick 为 24 MHz 计数；raw 为计数，pre/post 为 mg，az 为 mm/s²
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
