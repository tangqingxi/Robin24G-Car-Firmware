#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定高度多 PWM 档位日志的桨风压力补偿拟合与独立验证。

用 PM 帧里的温补压力和四路实际 PWM：
  1. 按 PWM 平稳段取温补压力中位数；
  2. 用前后停桨段读数按时间插值得到基线；
  3. 每档压力偏差 = 段中位数 - 基线；
  4. 拟合 PWM → 压力偏差分段线性表；
  5. 用独立日志验证压力偏差、HB 偏移和换档假垂速。

PM 日志没有温度列时只报告缺失，不拟合温度项。第一版 PWM 取四路平均。
用法：
  python tools/analyze_baro_pwm_comp.py
  python tools/analyze_baro_pwm_comp.py --fit a.csv b.csv --validate c.csv --json out.json
"""
import argparse
import bisect
import csv
import json
import os
import statistics
from pathlib import Path

# 带桨固定高度多档位：用于拟合。
FIT_DEFAULT = [
    "data/logs/baro_comp_20261207_132307.csv",
    "data/logs/baro_comp_20261207_133439.csv",
    "data/logs/baro_comp_20261207_133010.csv",
]
# 独立验证：整轮保留，不参与拟合。
VALIDATE_DEFAULT = [
    "data/logs/baro_comp_20261206_204024.csv",
]
# 205055/205727 的 190 PWM 压力偏差接近 0，按无桨/单档参考处理，不参与拟合。

PWM_TOL = 1.5       # 平稳段内平均 PWM 允许波动
MIN_SEG_SAMPLES = 80  # 约 1.25 s @ 64 Hz
LEVEL_TOL = 10      # 同一档位聚类容差
# 首版表使用的目标档位；120/127 是换档/另一轮中间点，不作为拟合档位。
FIT_LEVELS_DEFAULT = [60, 140, 190, 330]
SIM_HZ = 200        # 当前控制拍
HEIGHT_ALPHA_Q16 = 9509  # 5 Hz 高度低通 @ 200 Hz
VZ_WINDOW = 130     # 当前最小二乘窗口


def load_pm(path):
    """读取一根日志的 PM 行：时间、四路平均 PWM、温补压力。"""
    rows = []
    with open(path, newline="", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        has_temp = False
        for rec in reader:
            if rec.get("kind") != "PM":
                continue
            if rec.get("temp_raw"):
                has_temp = True
            try:
                t = float(rec["rel_s"])
                p = int(rec["p_01pa"])
                pwm = [int(rec[f"pwm{i}"]) for i in range(4)]
            except (KeyError, ValueError):
                continue
            rows.append((t, sum(pwm) / 4.0, p))
    rows.sort()
    return rows, has_temp


def stable_segments(rows):
    """按平均 PWM 变化切分平稳段，返回段中位数和样本数。"""
    segs = []
    start = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or abs(rows[i][1] - rows[start][1]) > PWM_TOL:
            if i - start >= MIN_SEG_SAMPLES:
                seg = rows[start:i]
                segs.append({
                    "t0": seg[0][0], "t1": seg[-1][0],
                    "tm": (seg[0][0] + seg[-1][0]) / 2.0,
                    "pwm": statistics.median(x[1] for x in seg),
                    "p": statistics.median(x[2] for x in seg),
                    "n": len(seg),
                })
            start = i
    return segs


def segment_deltas(path):
    """用前后停桨段插值基线，计算每个 PWM 平稳段的压力偏差。"""
    rows, has_temp = load_pm(path)
    segs = stable_segments(rows)
    zeros = [s for s in segs if s["pwm"] <= 5]
    out = []
    for seg in segs:
        if seg["pwm"] <= 5:
            continue
        before = [z for z in zeros if z["tm"] < seg["tm"]]
        after = [z for z in zeros if z["tm"] > seg["tm"]]
        if before and after:
            a, b = before[-1], after[0]
            base = a["p"] + (b["p"] - a["p"]) * (
                seg["tm"] - a["tm"]) / (b["tm"] - a["tm"])
        elif before:
            base = before[-1]["p"]
        elif after:
            base = after[0]["p"]
        else:
            continue
        seg = dict(seg)
        seg["base"] = base
        seg["delta"] = seg["p"] - base
        seg["file"] = os.path.basename(path)
        seg["has_temp"] = has_temp
        out.append(seg)
    return out


def fit_table(fit_rows, levels_filter):
    """按目标档位取段偏差中位数，生成含 0 点的分段线性表。"""
    table = [(0.0, 0.0)]
    for target in levels_filter:
        items = [s for s in fit_rows
                 if abs(s["pwm"] - target) <= LEVEL_TOL]
        if not items:
            continue
        table.append((statistics.median(x["pwm"] for x in items),
                      statistics.median(x["delta"] for x in items)))
    return table


def interp(table, pwm):
    if pwm <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if pwm <= x1:
            return y0 + (y1 - y0) * (pwm - x0) / (x1 - x0)
    return table[-1][1]


def replay_vz(rows, table, compensated):
    """按当前 5 Hz 高度低通 + 130 点最小二乘复算垂速（简化离线回放）。"""
    zero_rows = [r for r in rows if r[1] <= 5]
    if not zero_rows:
        return []
    zero_pa = statistics.median(r[2] for r in zero_rows[:max(1, len(zero_rows) // 3)])
    times = [r[0] for r in rows]
    alpha = HEIGHT_ALPHA_Q16 / 65536.0
    h = 0.0
    ring = []
    out = []
    t = rows[0][0]
    first = True
    while t <= rows[-1][0]:
        i = bisect.bisect_right(times, t) - 1
        if i < 0:
            i = 0
        p = rows[i][2]
        if compensated:
            p -= interp(table, rows[i][1])
        hb_mm = (zero_pa - p) * 8.5
        if first:
            h = hb_mm
            first = False
        h += alpha * (hb_mm - h)
        ring.append(h)
        if len(ring) > VZ_WINDOW:
            ring.pop(0)
        if len(ring) == VZ_WINDOW:
            n = VZ_WINDOW
            total = sum(ring)
            weighted = sum(k * x for k, x in enumerate(ring))
            covariance2 = 2 * weighted - (n - 1) * total
            denominator = n * (n * n - 1)
            out.append((t, covariance2 * 1200.0 / denominator))
        t += 1.0 / SIM_HZ
    return out


def transitions(rows):
    """PWM 发生大于 10 的变化，合并 1 s 内的连续边沿。"""
    edges = []
    for i in range(1, len(rows)):
        if abs(rows[i][1] - rows[i - 1][1]) > 10:
            edges.append(rows[i][0])
    merged = []
    for t in edges:
        if not merged or t - merged[-1] > 1.0:
            merged.append(t)
    return merged


def peak_abs(series, t0, span=2.0):
    vals = [v for t, v in series if t0 <= t <= t0 + span]
    return max((abs(v) for v in vals), default=0.0) / 1000.0


def analyze(fit_files, validate_files, levels_filter):
    fit_rows = []
    for path in fit_files:
        fit_rows.extend(segment_deltas(path))
    table = fit_table(fit_rows, levels_filter)

    report = {
        "fit_files": fit_files,
        "validate_files": validate_files,
        "fit_levels": levels_filter,
        "table_01pa": [[round(x, 1), round(y, 1)] for x, y in table],
        "table_rounded_01pa": [[int(round(x)), int(round(y))] for x, y in table],
        "fit_segments": [
            {"file": s["file"], "pwm": round(s["pwm"], 1),
             "delta_01pa": round(s["delta"], 1),
             "hb_mm": round(s["delta"] * 8.5, 1),
             "t0": round(s["t0"], 2), "t1": round(s["t1"], 2)}
            for s in fit_rows
        ],
        "validation": [],
        "temperature": "PM 日志无温度列，未拟合温度项",
    }
    for path in validate_files:
        rows, has_temp = load_pm(path)
        segs = segment_deltas(path)
        val = []
        for seg in segs:
            pred = interp(table, seg["pwm"])
            resid = seg["delta"] - pred
            val.append({
                "file": os.path.basename(path),
                "pwm": round(seg["pwm"], 1),
                "delta_01pa": round(seg["delta"], 1),
                "pred_01pa": round(pred, 1),
                "resid_01pa": round(resid, 1),
                "hb_raw_mm": round(seg["delta"] * 8.5, 1),
                "hb_resid_mm": round(resid * 8.5, 1),
            })
        raw = replay_vz(rows, table, False)
        comp = replay_vz(rows, table, True)
        peaks = []
        for t0 in transitions(rows):
            peaks.append({
                "t": round(t0, 2),
                "raw_peak_m_s": round(peak_abs(raw, t0), 3),
                "comp_peak_m_s": round(peak_abs(comp, t0), 3),
            })
        report["validation"].append({
            "file": os.path.basename(path),
            "has_temperature": has_temp,
            "segments": val,
            "transitions": peaks,
            "max_raw_peak_m_s": max((p["raw_peak_m_s"] for p in peaks), default=0),
            "max_comp_peak_m_s": max((p["comp_peak_m_s"] for p in peaks), default=0),
        })
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--fit", nargs="+", default=FIT_DEFAULT)
    ap.add_argument("--validate", nargs="+", default=VALIDATE_DEFAULT)
    ap.add_argument("--levels", nargs="+", type=int,
                    default=FIT_LEVELS_DEFAULT,
                    help="拟合目标档位，默认 60 140 190 330")
    ap.add_argument("--json", help="可选：输出 JSON 报告")
    args = ap.parse_args()
    report = analyze(args.fit, args.validate, args.levels)
    print("拟合档位表（PWM, 0.1 Pa）：")
    for pwm, delta in report["table_rounded_01pa"]:
        print(f"  {pwm:4d} -> {delta:5d}  ({delta * 8.5:.0f} mm)")
    print("独立验证：")
    for val in report["validation"]:
        print(f"  {val['file']}  温度列={val['has_temperature']}")
        for seg in val["segments"]:
            print("    pwm={pwm:6.1f} 偏差={delta_01pa:7.1f} "
                  "预测={pred_01pa:7.1f} 残差={resid_01pa:7.1f} "
                  "HB残差={hb_resid_mm:7.1f} mm".format(**seg))
        print(f"    换档峰值：raw {val['max_raw_peak_m_s']:.3f} m/s，"
              f"comp {val['max_comp_peak_m_s']:.3f} m/s")
    print("温度：" + report["temperature"])
    if args.json:
        Path(args.json).write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print("JSON：", args.json)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
