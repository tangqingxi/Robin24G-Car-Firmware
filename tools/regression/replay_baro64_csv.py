#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用实际 Baro64Est.c 回放板测 CSV，检查 K3 候选的滤波响应。

CSV 只保存约 10 Hz 的 B6 温补压力点，因此回放按每条压力点自身的
pressure_tick 推进；估计器仍按实际 tick 差计算 dt。脚本会：
  1. 编译 baro64_csv_cli.c（K3 候选构建，高度 τ=3000 ms）；
  2. 把 B6 的 p_01pa / pressure_tick 去重后逐条送入；
  3. 统计台面抬放事件的 63% 响应时间和停稳窗口的高度波动、垂速回零。

运行：
    python tools/regression/replay_baro64_csv.py \
        data/experiments/20261205_baro64_lift/raw/baro_comp_20261205_230831.csv
"""
import argparse
import csv
import subprocess
import sys
import tempfile
from pathlib import Path

BOARD_TICKS_PER_S = 24_000_000
Q16 = 65536
MM_PER_01PA = 8.5  # 0.1 Pa 对应 8.5 mm


def q16_to_mm(q):
    """Q16 米对称舍入成整毫米。"""
    return round(q * 1000 / Q16)


def build_cli(root, out_dir):
    """按 K3 候选参数编译回放 CLI。"""
    car = root / "telink_b85m_platform_src1015" / "demo" / "vendor" / "Robin_24G_Car"
    flight = car / "flight"
    sdk = root / "telink_b85m_platform_src1015"
    includes = [
        sdk / "common",
        sdk / "demo" / "vendor" / "common" / "common",
        car,
        flight,
        flight / "measurement",
        flight / "estimation",
        flight / "control",
        flight / "diagnostics",
        car / "app",
        car / "board",
        sdk / "demo" / "vendor" / "Robin_24G_Bootloader",
        sdk / "chip" / "tc122x" / "drivers",
    ]
    exe = out_dir / "baro64_csv_cli.exe"
    cmd = [
        "gcc", "-std=c99", "-O2", "-fno-builtin",
        "-DFLIGHT_HOST_TEST=1", "-DCLOCK_SYS_CLOCK_HZ=24000000",
        "-DC_BARO64_K3_CAND=1", "-DC_FLIGHT_CONTROL_EN=1",
        "-DC_FLIGHT_BARO_EN=1", "-DC_BARO_SAMPLE_HZ=64",
        "-DFLIGHT_TUNING_GROUP=1", "-fpack-struct",
        *[f"-I{p}" for p in includes],
        str(root / "tools" / "regression" / "baro64_csv_cli.c"),
        str(flight / "diagnostics" / "Baro64Est.c"),
        "-o", str(exe), "-lm",
    ]
    subprocess.run(cmd, check=True)
    return exe


def read_pressure_points(csv_path):
    """读取 B6 的温补压力点和压力 tick，按 tick 去重。"""
    points = []
    seen = set()
    with open(csv_path, newline="", encoding="utf-8-sig") as fp:
        for row in csv.DictReader(fp):
            if row["kind"] != "B6" or not row["p_01pa"] or not row["pressure_tick"]:
                continue
            tick = int(row["pressure_tick"])
            if tick in seen:
                continue
            seen.add(tick)
            points.append((tick, int(row["p_01pa"])))
    return points


def replay(exe, points):
    """调用 CLI，返回 (相对秒, 高度 mm, 垂速 mm/s, 压力 0.1 Pa, 有效标志)。"""
    text = "".join(f"{tick} {pressure}\n" for tick, pressure in points)
    proc = subprocess.run([str(exe)], input=text, text=True,
                          capture_output=True, check=True)
    records = []
    prev = None
    rel = 0
    for line in proc.stdout.splitlines():
        if not line.startswith("S,"):
            continue
        _, tick, h_q16, vz_q16, ok = line.split(",")
        tick = int(tick)
        if prev is None:
            prev = tick
        # tick 差按无符号 32 位累加，覆盖板端回绕。
        rel += (tick - prev) & 0xFFFFFFFF
        prev = tick
        pressure = None
        records.append([rel / BOARD_TICKS_PER_S, q16_to_mm(int(h_q16)),
                        q16_to_mm(int(vz_q16)), pressure, int(ok)])
    # 压力点与 S 行一一对应，直接回填便于输出。
    for rec, (_, pressure) in zip(records, points):
        rec[3] = pressure
    return records


def median(values):
    values = sorted(values)
    n = len(values)
    if not n:
        return 0.0
    mid = n // 2
    return values[mid] if n % 2 else (values[mid - 1] + values[mid]) / 2.0


def window(records, t0, t1):
    return [r for r in records if t0 <= r[0] < t1]


def detect_events(records, min_dp=30, settle_s=10.0):
    """用 1 s 中位压力检测抬放事件；dp 为前后压力差（0.1 Pa）。"""
    if not records:
        return []
    events = []
    t = records[0][0]
    end = records[-1][0]
    prev_med = None
    while t + 1.0 <= end:
        chunk = [r[3] for r in window(records, t, t + 1.0) if r[4]]
        if not chunk:
            prev_med = None
            t += 1.0
            continue
        med = median(chunk)
        if prev_med is not None and abs(med - prev_med) >= min_dp:
            events.append({"t": t, "dp": med - prev_med,
                           "p_before": prev_med, "p_after": med})
            # 跳过接下来 3 s，避免同一动作被重复检测。
            t += 3.0
            prev_med = None
            continue
        prev_med = med
        t += 1.0
    # 合并 10 s 内重复事件，保留压力差最大的一个。
    merged = []
    for ev in events:
        if merged and ev["t"] - merged[-1]["t"] < settle_s:
            if abs(ev["dp"]) > abs(merged[-1]["dp"]):
                merged[-1] = ev
        else:
            merged.append(ev)
    return merged


def event_metrics(records, ev, settle_s=10.0):
    # 事件在相邻 1 s 窗口之间被检测到；动作起点取前一个窗口起点，
    # 避免把“检测时刻”当成阶跃起点而低估 63% 响应时间。
    t_start = ev["t"] - 1.0
    before = window(records, t_start - 2.0, t_start)
    after = window(records, t_start + settle_s, t_start + settle_s + 3.0)
    if not before or not after:
        return None
    h0 = median([r[1] for r in before])
    h1 = median([r[1] for r in after])
    target = h0 + 0.632 * (h1 - h0)
    cross = None
    rising = h1 >= h0
    for r in window(records, t_start, t_start + settle_s):
        if (rising and r[1] >= target) or (not rising and r[1] <= target):
            cross = r[0]
            break
    return {"t": t_start, "dp": ev["dp"],
            "expected_mm": -ev["dp"] * MM_PER_01PA,
            "h_before": h0, "h_after": h1, "dh": h1 - h0,
            "t63": None if cross is None else cross - t_start}


def still_windows(records, events, min_len=4.0, max_pp=10.0,
                  settle_s=9.0, step=1.0):
    """找停稳窗口：每秒中位压力的波动小，且距最近事件至少 settle_s。

    原始压力有约 ±20 个 0.1 Pa 的噪声，直接看 4 s 峰峰值会误判；
    这里先取每秒中位数，再要求这些中位数的范围不超过 max_pp。
    """
    result = []
    if not records:
        return result
    t = records[0][0]
    end = records[-1][0]
    while t + min_len <= end:
        chunk = [r for r in window(records, t, t + min_len) if r[4]]
        meds = []
        for k in range(int(min_len)):
            sub = [r[3] for r in window(records, t + k, t + k + 1.0) if r[4]]
            if sub:
                meds.append(median(sub))
        if len(chunk) >= 8 and len(meds) >= int(min_len):
            pp = max(meds) - min(meds)
            recent = [e for e in events if 0 <= t - e["t"] < settle_s]
            if pp <= max_pp and not recent:
                hs = [r[1] for r in chunk]
                vs = [r[2] for r in chunk]
                mean_h = sum(hs) / len(hs)
                var = sum((h - mean_h) ** 2 for h in hs) / len(hs)
                result.append({
                    "t0": t, "t1": t + min_len,
                    "h_mean": mean_h, "h_pp": max(hs) - min(hs),
                    "h_std": var ** 0.5,
                    "vz_med": median(vs),
                    "vz_max": max(abs(v) for v in vs),
                })
        t += step
    # 合并重叠窗口，只保留第一个覆盖的连续段。
    merged = []
    for w in result:
        if merged and w["t0"] <= merged[-1]["t1"] + 1.0:
            # 取更长覆盖范围里峰峰值最大的一段做上界。
            merged[-1]["t1"] = max(merged[-1]["t1"], w["t1"])
            merged[-1]["h_pp"] = max(merged[-1]["h_pp"], w["h_pp"])
            merged[-1]["h_std"] = max(merged[-1]["h_std"], w["h_std"])
            merged[-1]["vz_max"] = max(merged[-1]["vz_max"], w["vz_max"])
            merged[-1]["vz_med"] = max(merged[-1]["vz_med"], w["vz_med"])
        else:
            merged.append(dict(w))
    return merged


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, help="回放明细 CSV 输出路径")
    parser.add_argument("--min-dp", type=float, default=30.0,
                        help="事件检测的最小压力差，0.1 Pa")
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[2]
    points = read_pressure_points(args.csv)
    if not points:
        print("没有可用的 B6 温补压力点", file=sys.stderr)
        return 2
    with tempfile.TemporaryDirectory(prefix="baro64_replay_") as tmp:
        exe = build_cli(root, Path(tmp))
        records = replay(exe, points)

    valid = [r for r in records if r[4]]
    if not valid:
        print("回放后没有有效估计值", file=sys.stderr)
        return 2

    if args.out:
        with open(args.out, "w", newline="", encoding="utf-8") as fp:
            writer = csv.writer(fp)
            writer.writerow(["t_s", "h_mm", "vz_mm_s", "p_01pa", "valid"])
            writer.writerows(records)

    events = detect_events(records, args.min_dp)
    print(f"回放点 {len(points)}，有效估计 {len(valid)}，"
          f"覆盖 {records[-1][0]:.1f} s")
    print(f"高度低通 τ={3000} ms，垂速低通 τ={2000} ms")
    print("\n抬放事件（63% 响应按事件起点计）：")
    print("  t(s)   dp(0.1Pa)  预期Δh(mm)  实测Δh(mm)  t63(s)")
    for ev in events:
        m = event_metrics(records, ev)
        if not m:
            continue
        t63 = "—" if m["t63"] is None else f"{m['t63']:.2f}"
        print(f"  {m['t']:6.1f} {m['dp']:+9.0f} {m['expected_mm']:+11.0f} "
              f"{m['dh']:+11.0f} {t63:>7}")
    print("\n停稳窗口（压力峰峰值 ≤10 个 0.1 Pa，距事件 ≥9 s）：")
    print("  起止(s)        h均值(mm)  h峰峰(mm)  h标准差(mm)  |vz|中位  |vz|最大")
    for w in still_windows(records, events):
        print(f"  {w['t0']:5.1f}-{w['t1']:5.1f} "
              f"{w['h_mean']:+10.1f} {w['h_pp']:10.1f} {w['h_std']:11.2f} "
              f"{w['vz_med']:9.3f} {w['vz_max']:9.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
