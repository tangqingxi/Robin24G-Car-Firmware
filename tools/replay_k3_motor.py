#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""电机台架压力离线回放：实际 Baro64Est.c + K3Hold.c，比较旧/新修正限幅。

用法：
  python tools/replay_k3_motor.py --csv bench.csv --lock-tick 0x12345678
  python tools/replay_k3_motor.py --csv bench.csv --out compare.csv

CSV 由 tools/uart_sensor_monitor.py --baro-comp 采集。优先使用 PM 帧
（pressure_tick + p_01pa + pwm0..3）；没有 PM 时退回 B6 帧。K3 短按
MK 帧作为默认锁高时刻；也可用 --lock-tick 显式指定。

两组回放都固定悬停 PWM 176、500 ms 切入、垂速 P=4、I=0.10：
  old：保留旧 ±40 杆量限幅和按修正量冻结积分；
  new：当前去 ±40 限幅逻辑，只看实际 PWM 边界冻结。
输出比较 CSV 同时保留台架四路实际 PWM 和两版请求 PWM，列名分开。
"""
import argparse
import csv
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CAR = ROOT / "telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car"
FLIGHT = CAR / "flight"
DIAG = FLIGHT / "diagnostics"
CONTROL = FLIGHT / "control"
MEASURE = FLIGHT / "measurement"
INCLUDES = [
    ROOT / "telink_b85m_platform_src1015/common",
    ROOT / "telink_b85m_platform_src1015/demo/vendor/common/common",
    CAR, FLIGHT, MEASURE, FLIGHT / "estimation", CONTROL, DIAG,
    CAR / "app", CAR / "board",
    ROOT / "telink_b85m_platform_src1015/demo/vendor/Robin_24G_Bootloader",
    ROOT / "telink_b85m_platform_src1015/chip/tc122x/drivers",
]
SOURCES = [
    ROOT / "tools/regression/replay_k3_motor.c",
    DIAG / "Baro64Est.c",
    CONTROL / "K3Hold.c",
    CONTROL / "MotorMixer.c",
]


def find_gcc():
    for cand in (os.environ.get("CC"), shutil.which("gcc"),
                 r"D:\app\Visual Studio Code2025\c\MinGW\bin\gcc.exe"):
        if cand and Path(cand).is_file():
            return cand
    raise SystemExit("找不到 gcc；请设置 CC 或安装 MinGW")


def build_replay(gcc, out_exe, legacy, pwm, ramp_ms, vz_p):
    cmd = [gcc, "-std=c99", "-O2", "-fno-builtin",
           "-DFLIGHT_HOST_TEST=1", "-DCLOCK_SYS_CLOCK_HZ=24000000",
           "-DC_BARO64_K3_CASCADE_HOVER166=1", "-DC_FLIGHT_CONTROL_EN=1",
           "-DC_FLIGHT_BARO_EN=1", "-DC_BARO_SAMPLE_HZ=64",
           "-DC_BARO_OSR=8", "-DFLIGHT_TUNING_GROUP=1",
           f"-DC_K3_HOLD_VZ_P={vz_p}",
           f"-DC_K3_HOLD_HOVER_PWM={pwm}",
           f"-DC_K3_HOLD_ENTRY_RAMP_MS={ramp_ms}",
           f"-DC_K3_HOLD_HOVER_LEGACY_LIMIT={1 if legacy else 0}",
           "-fpack-struct"]
    cmd += [f"-I{path}" for path in INCLUDES]
    cmd += [str(path) for path in SOURCES]
    cmd += ["-o", str(out_exe), "-lm"]
    proc = subprocess.run(cmd, text=True, encoding="utf-8",
                          errors="replace", capture_output=True)
    if proc.returncode:
        raise SystemExit("回放编译失败：\n" + proc.stderr)


def _float(text, default=0.0):
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


def _int(text, default=0):
    try:
        return int(str(text), 0)
    except (TypeError, ValueError):
        return default


def load_rows(csv_path):
    with open(csv_path, newline="", encoding="utf-8-sig") as fp:
        return list(csv.DictReader(fp))


def pick_samples(rows):
    """优先 PM；没有 PM 时用 B6。按 CSV 顺序去重并保留台架 PWM。"""
    use_pm = any(r.get("kind") == "PM" for r in rows)
    kind = "PM" if use_pm else "B6"
    samples = []
    seen = set()
    for row in rows:
        if row.get("kind") != kind:
            continue
        tick_text = row.get("pressure_tick") or row.get("tick")
        if not tick_text or row.get("p_01pa") in (None, ""):
            continue
        tick = _int(tick_text)
        if tick in seen:
            continue
        seen.add(tick)
        pwm = [_int(row.get(f"pwm{i}"), 0) for i in range(4)]
        rel = _float(row.get("rel_s"), 0.0)
        samples.append({"tick": tick, "pressure": _int(row["p_01pa"]),
                        "pwm": pwm, "rel_s": rel, "kind": kind})
    return samples


def pick_marker(rows):
    for row in rows:
        if row.get("kind") == "MK":
            return _int(row.get("tick")), _float(row.get("rel_s"), 0.0)
    return None, None


def run_replay(gcc, exe, samples_txt, lock_tick, out_csv, legacy,
               pwm, ramp_ms, vz_p):
    build_replay(gcc, exe, legacy, pwm, ramp_ms, vz_p)
    proc = subprocess.run([str(exe), str(samples_txt), str(lock_tick),
                           str(out_csv)], text=True, encoding="utf-8",
                          errors="replace", capture_output=True)
    if proc.returncode:
        raise SystemExit("回放运行失败：\n" + proc.stderr)


def read_replay(path):
    with open(path, newline="", encoding="utf-8") as fp:
        return list(csv.DictReader(fp))


def merge(old_rows, new_rows, samples, out_csv):
    old_by_tick = {_int(r["tick"]): r for r in old_rows}
    new_by_tick = {_int(r["tick"]): r for r in new_rows}
    first_rel = samples[0]["rel_s"] if samples else 0.0
    sample_rel = [s["rel_s"] - first_rel for s in samples]
    si = 0
    bench = None
    header = ["tick", "rel_s", "mode", "hb_mm", "h_mm", "vz_mm_s",
              "old_trim", "old_req_thr", "old_req_pwm", "old_flags",
              "new_trim", "new_req_thr", "new_req_pwm", "new_flags",
              "bench_tick", "bench_p_01pa", "bench_pa",
              "bench_pwm0", "bench_pwm1", "bench_pwm2", "bench_pwm3"]
    merged = []
    # 保持回放 CSV 的时间顺序，不按 raw tick 排序，覆盖 32 位 tick 回绕。
    for old in old_rows:
        tick = _int(old["tick"])
        new = new_by_tick.get(tick)
        if not new:
            continue
        rel = _float(old["rel_s"])
        while si < len(samples) and sample_rel[si] <= rel + 1e-9:
            bench = samples[si]
            si += 1
        row = {
            "tick": tick, "rel_s": f"{rel:.3f}", "mode": old["mode"],
            "hb_mm": old["hb_mm"], "h_mm": old["h_mm"],
            "vz_mm_s": old["vz_mm_s"],
            "old_trim": old["trim"], "old_req_thr": old["req_thr"],
            "old_req_pwm": old["req_pwm"], "old_flags": old["limit_flags"],
            "new_trim": new["trim"], "new_req_thr": new["req_thr"],
            "new_req_pwm": new["req_pwm"], "new_flags": new["limit_flags"],
        }
        if bench:
            row.update({
                "bench_tick": bench["tick"],
                "bench_p_01pa": bench["pressure"],
                "bench_pa": f"{bench['pressure'] / 10.0:.1f}",
                "bench_pwm0": bench["pwm"][0],
                "bench_pwm1": bench["pwm"][1],
                "bench_pwm2": bench["pwm"][2],
                "bench_pwm3": bench["pwm"][3],
            })
        merged.append(row)
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as fp:
        writer = csv.DictWriter(fp, fieldnames=header, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(merged)
    return merged


def summarize(merged, samples, lock_tick, window, settle):
    # 回放从首个压力样本开始计时；锁高行取第一个到达锁高 tick 的控制拍。
    lock_row = None
    for row in merged:
        if (((_int(row["tick"]) - lock_tick) & 0xFFFFFFFF)
                < 0x80000000):
            lock_row = row
            break
    if lock_row is None:
        print("警告：锁高 tick 晚于日志末尾")
        return
    active = next((r for r in merged
                   if _int(r["tick"]) >= _int(lock_row["tick"])
                   and _int(r["mode"]) == 1), None)
    if active is None:
        print("警告：锁高后 K3 未进入 ACTIVE（检查气压零点/锁定时刻）")
        active = lock_row
    lock_rel = _float(active["rel_s"])

    first_rel = samples[0]["rel_s"] if samples else 0.0
    pre = [s["pressure"] for s in samples
           if lock_rel - window <= s["rel_s"] - first_rel < lock_rel]
    post = [s["pressure"] for s in samples
            if lock_rel <= s["rel_s"] - first_rel <= lock_rel + window]
    if pre and post:
        before = sum(pre) / len(pre)
        after = sum(post) / len(post)
        delta_pa = (after - before) / 10.0
        direction = "升" if delta_pa > 0 else ("降" if delta_pa < 0 else "不变")
        print(f"压力：锁高前 {window:.1f}s 均值 {before / 10.0:.1f} Pa，"
              f"锁高后 {window:.1f}s 均值 {after / 10.0:.1f} Pa，"
              f"Δ={delta_pa:+.1f} Pa（{direction}）")
    else:
        print("压力：锁高前后窗口样本不足，无法比较")

    vz_rows = [r for r in merged
               if lock_rel + settle <= _float(r["rel_s"]) <= lock_rel + window]
    if vz_rows:
        vz_mean = sum(_float(r["vz_mm_s"]) for r in vz_rows) / len(vz_rows)
        estimate = "下降" if vz_mean < 0 else "上升"
        print(f"估计垂速：锁高后 {settle:.1f}-{window:.1f}s 均值 "
              f"{vz_mean:+.1f} mm/s（{estimate}）")
    else:
        print("估计垂速：锁高后样本不足")

    old_limit = next((r for r in merged
                      if _int(r["tick"]) >= _int(active["tick"])
                      and (abs(_int(r["old_trim"])) >= 40
                           or (_int(r["old_flags"]) & 0x04))), None)
    if old_limit:
        print(f"旧版首次 ±40：rel_s={_float(old_limit['rel_s']):.3f}s，"
              f"trim={old_limit['old_trim']}，"
              f"req_pwm={old_limit['old_req_pwm']}")
    else:
        print("旧版首次 ±40：本段未触及")

    diff = next((r for r in merged
                 if _int(r["tick"]) >= _int(active["tick"])
                 and _int(r["old_req_pwm"]) != _int(r["new_req_pwm"])), None)
    if diff:
        print(f"两版请求 PWM 首次不同：rel_s={_float(diff['rel_s']):.3f}s，"
              f"old={diff['old_req_pwm']}（trim={diff['old_trim']}），"
              f"new={diff['new_req_pwm']}（trim={diff['new_trim']}）")
    else:
        print("两版请求 PWM：本段未出现差异")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, type=Path,
                        help="uart_sensor_monitor --baro-comp 保存的 CSV")
    parser.add_argument("--lock-tick", type=lambda s: int(s, 0),
                        help="锁高板端 tick；默认取第一条 MK 标记")
    parser.add_argument("--out", type=Path,
                        help="比较 CSV 输出路径；默认在输入旁加 _compare.csv")
    parser.add_argument("--pwm", type=int, default=176, help="悬停基准 PWM")
    parser.add_argument("--ramp-ms", type=int, default=500,
                        help="切入过渡时间 ms")
    parser.add_argument("--vz-p", type=int, default=4, help="垂速 P")
    parser.add_argument("--window", type=float, default=2.0,
                        help="压力/垂速统计窗口 s")
    parser.add_argument("--settle", type=float, default=0.5,
                        help="垂速统计起始延迟 s")
    args = parser.parse_args()

    rows = load_rows(args.csv)
    samples = pick_samples(rows)
    if len(samples) < 16:
        raise SystemExit("压力样本不足：需要至少 16 条 PM/B6")
    marker_tick, marker_rel = pick_marker(rows)
    lock_tick = args.lock_tick if args.lock_tick is not None else marker_tick
    if lock_tick is None:
        raise SystemExit("日志没有 MK 标记，请用 --lock-tick 指定锁高时刻")

    out = args.out or args.csv.with_name(args.csv.stem + "_compare.csv")
    gcc = find_gcc()
    with tempfile.TemporaryDirectory(prefix="replay_k3_") as tmp:
        tmp = Path(tmp)
        samples_txt = tmp / "samples.txt"
        with open(samples_txt, "w", encoding="utf-8") as fp:
            for s in samples:
                fp.write(f"{s['tick']} {s['pressure']}\n")
        old_csv = out.with_name(out.stem + "_old.csv")
        new_csv = out.with_name(out.stem + "_new.csv")
        run_replay(gcc, tmp / "old.exe", samples_txt, lock_tick, old_csv,
                   True, args.pwm, args.ramp_ms, args.vz_p)
        run_replay(gcc, tmp / "new.exe", samples_txt, lock_tick, new_csv,
                   False, args.pwm, args.ramp_ms, args.vz_p)
    merged = merge(read_replay(old_csv), read_replay(new_csv), samples, out)

    print(f"台架样本：{len(samples)} 条（{samples[0]['kind']}），"
          f"锁高 tick={lock_tick}"
          + (f"（MK rel={marker_rel:.3f}s）" if marker_tick is not None else ""))
    print(f"比较 CSV：{out}")
    print(f"旧版逐拍：{old_csv}")
    print(f"新版逐拍：{new_csv}")
    summarize(merged, samples, lock_tick, args.window, args.settle)
    return 0


if __name__ == "__main__":
    sys.exit(main())
