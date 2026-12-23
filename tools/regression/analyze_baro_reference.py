#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仅气压高度/垂速参考与 AZ/HB 融合输出对比。

高度单位 m，垂速单位 m/s；输出每段日志的均值、标准差和峰峰值，
用于判断融合输出是否比纯气压参考更平滑、是否引入偏差。
读取 data/logs 下的固定日志，运行时需保证文件存在。
"""
import csv
import math
import sys

FILES = [
    r"E:\泡沫纸飞机\code\data\logs\vf_20261126_200720.csv",
    r"E:\泡沫纸飞机\code\data\logs\vf_20261126_201410.csv",
    r"E:\泡沫纸飞机\code\data\logs\vf_20261126_202601.csv",
]


def stats(v):
    n = len(v)
    m = sum(v) / n
    var = sum((x - m) ** 2 for x in v) / n
    return m, math.sqrt(var), max(v) - min(v)


for path in FILES:
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    hb = [r for r in rows if r["kind"] == "HBV"]
    vf = [r for r in rows if r["kind"] == "VF"]
    h = [(float(r["rel_s"]), float(r["hb_m"])) for r in hb]
    # 用真实样本时间戳做相邻差分，得到仅气压垂速（m/s）；
    # dt<=0 的重复时间戳必须跳过，避免除零或假速度。
    vb = []
    for i in range(1, len(h)):
        dt = h[i][0] - h[i - 1][0]
        if dt > 0:
            vb.append((h[i][0], (h[i][1] - h[i - 1][1]) / dt))
    fh = [(float(r["rel_s"]), float(r["h_m"])) for r in vf]
    fv = [(float(r["rel_s"]), float(r["vz_mps"])) for r in vf]
    hm, hs, hp = stats([x[1] for x in h])
    fm, fs, fp = stats([x[1] for x in fh])
    vm, vs, vp = stats([x[1] for x in vb])
    fvm, fvs, fvp = stats([x[1] for x in fv])
    print(path.split("\\")[-1])
    print(f"  baro h mean/sd/pp = {hm:.4f}/{hs:.4f}/{hp:.4f} m")
    print(f"  fused h mean/sd/pp = {fm:.4f}/{fs:.4f}/{fp:.4f} m")
    print(f"  baro vz mean/sd/pp = {vm:.4f}/{vs:.4f}/{vp:.4f} m/s")
    print(f"  fused vz mean/sd/pp = {fvm:.4f}/{fvs:.4f}/{fvp:.4f} m/s")
