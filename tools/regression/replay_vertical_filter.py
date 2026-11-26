#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用实际 VerticalFilter C 模块回放 AZ/HB，并生成 A/B 对照 CSV。

用法（仓库根目录）：
  python tools/regression/replay_vertical_filter.py ^
    data\logs\azhb_20261126_130906.csv
"""
import csv
import math
import os
import subprocess
import sys
import tempfile
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAR = ROOT / "telink_b85m_platform_src1015" / "demo" / "vendor" / "Robin_24G_Car"
FILTER = CAR / "flight" / "estimation" / "VerticalFilter.c"
CLI = ROOT / "tools" / "regression" / "vertical_filter_replay.c"
Q16 = 65536


def unwrap_tick(prev, raw):
    if prev is None:
        return raw
    d = (raw - prev + 0x80000000) & 0xFFFFFFFF
    d -= 0x80000000
    return prev + d


def load_events(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
    prev = None
    out = []
    for r in rows:
        raw = int(r["tick"]) & 0xFFFFFFFF
        u = unwrap_tick(prev, raw)
        prev = u
        out.append({"rel_s": float(r["rel_s"]), "tick": raw, "u": u,
                    "kind": r["kind"], "seq": int(r["seq"]),
                    "value": int(r["value"]), "valid": int(r["valid"]),
                    "zero": int(r["zero_ready"])})
    out.sort(key=lambda x: x["u"])
    return out


def compile_cli(exe):
    cmd = ["gcc", "-std=c99", "-O2", "-DFLIGHT_HOST_TEST=1",
           "-DCLOCK_SYS_CLOCK_HZ=24000000",
           f"-I{ROOT / 'telink_b85m_platform_src1015' / 'common'}",
           f"-I{CAR / 'flight'}",
           f"-I{CAR / 'flight' / 'estimation'}",
           f"-I{CAR / 'flight' / 'measurement'}",
           str(CLI), str(FILTER), "-o", str(exe)]
    subprocess.run(cmd, check=True)


def run_filter(bin_path, h0_q16, events, bias_mps2):
    fd, tmp_name = tempfile.mkstemp(suffix=".csv", prefix="vf_")
    os.close(fd)
    norm = Path(tmp_name)
    with norm.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        for e in events:
            if not e["valid"]:
                continue
            if e["kind"] == "AZ":
                a = e["value"] / 1000.0
                va = round(a * Q16)
                vb = round((a - bias_mps2) * Q16)
                w.writerow([e["tick"], "AZ", va, vb, e["seq"], 1])
            elif e["kind"] == "HB":
                hb = e["value"] / 1000.0
                w.writerow([e["tick"], "HB", round(hb * Q16), 0, e["seq"], 1])
    proc = subprocess.run([str(bin_path), str(h0_q16), str(norm)],
                          check=True, text=True, capture_output=True)
    try:
        norm.unlink()
    except OSError:
        pass
    rows = list(csv.DictReader(proc.stdout.splitlines()))
    return rows


def write_output(path, rows, events):
    fields = ["t_s", "az_mps2", "hb_m", "h_A_m", "vz_A_mps",
              "h_B_m", "vz_B_mps", "valid_A", "valid_B", "kind", "seq"]
    by_key = {(e["tick"], e["kind"], e["seq"]): e for e in events}
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            e = by_key.get((int(r["tick"]), r["kind"], int(r["seq"])))
            if e is None:
                continue
            w.writerow({
                "t_s": f"{e['rel_s']:.6f}",
                "az_mps2": "" if e["kind"] != "AZ" else f"{e['value']/1000.0:.6f}",
                "hb_m": "" if e["kind"] != "HB" else f"{e['value']/1000.0:.6f}",
                "h_A_m": f"{int(r['hA_q16'])/Q16:.6f}",
                "vz_A_mps": f"{int(r['vzA_q16'])/Q16:.6f}",
                "h_B_m": f"{int(r['hB_q16'])/Q16:.6f}",
                "vz_B_mps": f"{int(r['vzB_q16'])/Q16:.6f}",
                "valid_A": r["validA"], "valid_B": r["validB"],
                "kind": r["kind"], "seq": r["seq"],
            })


def window_stats(rows, kind, a, b, value_key):
    vals = [float(r[value_key]) for r in rows
            if r["kind"] == kind and a <= float(r["t_s"]) < b]
    return (len(vals), sum(vals) / len(vals) if vals else float("nan"),
            (max(vals) - min(vals) if vals else float("nan")))


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: replay_vertical_filter.py CSV")
    src = Path(sys.argv[1])
    events = load_events(src)
    az = [e for e in events if e["kind"] == "AZ" and e["valid"]
          and 5.0 <= e["rel_s"] < 25.0]
    bias = sum(e["value"] / 1000.0 for e in az) / len(az)
    hb = [e for e in events if e["kind"] == "HB" and e["valid"]]
    start = max((e for e in hb if e["rel_s"] <= 25.0),
                key=lambda e: e["rel_s"])
    h0_q16 = round(start["value"] / 1000.0 * Q16)
    start_u = start["u"]
    events = [e for e in events if e["u"] >= start_u]
    # 确保初始化 HB 只作为初值，不作为第一次修正。
    events = [e for e in events if not (e is start)]
    exe = Path(tempfile.mkdtemp(prefix="vf_bin_")) / "vf.exe"
    compile_cli(exe)
    rows = run_filter(exe, h0_q16, events, bias)
    out = ROOT / "data" / "logs" / "azhb_filter_compare.csv"
    write_output(out, rows, events)
    print(f"CSV: {out}")
    print(f"bias_mps2={bias:.6f} start_rel_s={start['rel_s']:.3f} h0_m={h0_q16/Q16:.6f}")
    # 读回导出的 CSV，统一做窗口统计。
    all_rows = list(csv.DictReader(open(out, encoding="utf-8-sig")))
    win = {"ground": (46, 53), "desktop": (57, 68), "return": (75, 90)}
    means = {}
    for label, (a, b) in win.items():
        means[label] = {
            "hb": window_stats(all_rows, "HB", a, b, "hb_m")[1],
            "hA": window_stats(all_rows, "HB", a, b, "h_A_m")[1],
            "hB": window_stats(all_rows, "HB", a, b, "h_B_m")[1],
        }
        vzA = window_stats(all_rows, "AZ", a, b, "vz_A_mps")
        vzB = window_stats(all_rows, "AZ", a, b, "vz_B_mps")
        print(f"{label}: hb={means[label]['hb']:.3f} "
              f"hA={means[label]['hA']:.3f} hB={means[label]['hB']:.3f} "
              f"vzA(mean,pp)=({vzA[1]:.4f},{vzA[2]:.4f}) "
              f"vzB=({vzB[1]:.4f},{vzB[2]:.4f})")
    for label in ("desktop", "return"):
        for key in ("hb", "hA", "hB"):
            means[label][key + "_rel"] = means[label][key] - means["ground"][key]
    print(f"desktop rel: hb={means['desktop']['hb_rel']:.3f} "
          f"hA={means['desktop']['hA_rel']:.3f} hB={means['desktop']['hB_rel']:.3f} "
          f"target diff A={means['desktop']['hA_rel']+0.735:.3f} "
          f"B={means['desktop']['hB_rel']+0.735:.3f}")
    print(f"return rel: hb={means['return']['hb_rel']:.3f} "
          f"hA={means['return']['hA_rel']:.3f} hB={means['return']['hB_rel']:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
