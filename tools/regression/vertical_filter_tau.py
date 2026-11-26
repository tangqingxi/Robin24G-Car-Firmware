#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""按 tau_s 生成 Kh/Kv（Q16），用实际 VerticalFilter C 模块跑 1 Hz A/B 对照。

用法：
  python "E:\泡沫纸飞机\code\tools\regression\vertical_filter_tau.py" ^
    "E:\泡沫纸飞机\code\data\logs\azhb_20261126_130906.csv"
"""
import csv
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
from replay_vertical_filter import (CAR, CLI, Q16, compile_cli, load_events)

TAUS = (1.0, 2.0, 3.0)
BASELINE = (0.5, 0.5)  # 原参照 Kh, Kv


def gains_for_tau(tau_s, period_s=1.0):
    lam = math.exp(-period_s / tau_s)
    kh = 1.0 - lam * lam
    kv = (1.0 - lam) ** 2 / period_s
    return kh, kv


def gains_q16(tau_s, period_s=1.0):
    kh, kv = gains_for_tau(tau_s, period_s)
    return round(kh * Q16), round(kv * Q16)


def run_group(exe, h0_q16, events, bias, kh_q16, kv_q16):
    fd, name = tempfile.mkstemp(suffix=".csv", prefix="vft_")
    os.close(fd)
    norm = Path(name)
    with norm.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        for e in events:
            if not e["valid"]:
                continue
            if e["kind"] == "AZ":
                a = e["value"] / 1000.0
                w.writerow([e["tick"], "AZ", round(a * Q16),
                            round((a - bias) * Q16), e["seq"], 1])
            elif e["kind"] == "HB":
                w.writerow([e["tick"], "HB", round(e["value"] / 1000.0 * Q16),
                            0, e["seq"], 1])
    proc = subprocess.run([str(exe), str(kh_q16), str(kv_q16),
                           str(h0_q16), str(norm)],
                          check=True, text=True, capture_output=True)
    try:
        norm.unlink()
    except OSError:
        pass
    return list(csv.DictReader(proc.stdout.splitlines()))


def metrics(rows, events, hkey, vkey):
    by = {(int(r["tick"]), r["kind"], int(r["seq"])): r for r in rows}
    def vals(kind, a, b, key):
        out = []
        for e in events:
            if e["kind"] != kind or not (a <= e["rel_s"] < b):
                continue
            r = by.get((e["tick"], e["kind"], e["seq"]))
            if r:
                out.append(int(r[key]) / Q16)
        return out
    def mean(v):
        return sum(v) / len(v) if v else float("nan")
    ground_h = mean(vals("HB", 46, 53, hkey))
    desk_h = mean(vals("HB", 57, 68, hkey)); desk = desk_h - ground_h
    ret_h = mean(vals("HB", 75, 90, hkey)); ret = ret_h - ground_h
    ret_all = vals("HB", 75, 90, hkey)
    ground_v = vals("AZ", 46, 53, vkey); desk_v = vals("AZ", 57, 68, vkey)
    ret_v = vals("AZ", 75, 90, vkey)
    return {
        "desktop_rel": desk, "desktop_err": desk + 0.735,
        "return_rel": ret, "return_pp": (max(ret_all) - min(ret_all)) if ret_all else float("nan"),
        "ground_h_pp": (max(vals("HB", 46, 53, hkey)) - min(vals("HB", 46, 53, hkey))) if ground_h == ground_h else float("nan"),
        "ground_vz_mean": mean(ground_v),
        "ground_vz_pp": (max(ground_v) - min(ground_v)) if ground_v else float("nan"),
        "desk_vz_mean": mean(desk_v), "desk_vz_pp": (max(desk_v) - min(desk_v)) if desk_v else float("nan"),
        "ret_vz_mean": mean(ret_v), "ret_vz_pp": (max(ret_v) - min(ret_v)) if ret_v else float("nan"),
    }


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: vertical_filter_tau.py CSV")
    src = Path(sys.argv[1])
    events = load_events(src)
    az = [e for e in events if e["kind"] == "AZ" and e["valid"]
          and 5.0 <= e["rel_s"] < 25.0]
    bias = sum(e["value"] / 1000.0 for e in az) / len(az)
    hb = [e for e in events if e["kind"] == "HB" and e["valid"]]
    start = max((e for e in hb if e["rel_s"] <= 25.0), key=lambda e: e["rel_s"])
    h0 = round(start["value"] / 1000.0 * Q16)
    use = [e for e in events if e["u"] >= start["u"] and e is not start]
    exe = Path(tempfile.mkdtemp(prefix="vft_bin_")) / "vf.exe"
    compile_cli(exe)

    groups = [("ref", 0.5, 32768, 32768)]
    for tau in TAUS:
        kh, kv = gains_q16(tau)
        groups.append((f"tau{tau:g}", tau, kh, kv))
    out = ROOT / "data" / "logs" / "azhb_filter_tau_compare.csv"
    stats_path = ROOT / "data" / "logs" / "azhb_filter_tau_stats.csv"
    summary = []
    with out.open("w", newline="", encoding="utf-8-sig") as fp:
        fields = ["label", "tau_s", "kh_q16", "kv_q16", "t_s", "kind",
                  "az_mps2", "hb_m", "h_m", "vz_mps", "valid"]
        w = csv.DictWriter(fp, fieldnames=fields)
        w.writeheader()
        for label, tau, kh, kv in groups:
            rows = run_group(exe, h0, use, bias, kh, kv)
            by = {(int(r["tick"]), r["kind"], int(r["seq"])): r for r in rows}
            for e in use:
                r = by.get((e["tick"], e["kind"], e["seq"]))
                if not r:
                    continue
                w.writerow({
                    "label": label, "tau_s": tau, "kh_q16": kh, "kv_q16": kv,
                    "t_s": f"{e['rel_s']:.6f}", "kind": e["kind"],
                    "az_mps2": "" if e["kind"] != "AZ" else f"{e['value']/1000.0:.6f}",
                    "hb_m": "" if e["kind"] != "HB" else f"{e['value']/1000.0:.6f}",
                    "h_m": f"{int(r['hA_q16'])/Q16:.6f}",
                    "vz_mps": f"{int(r['vzA_q16'])/Q16:.6f}",
                    "valid": r["validA"],
                })
            m = metrics(rows, use, "hA_q16", "vzA_q16")
            m.update(label=label, tau_s=tau, kh_q16=kh, kv_q16=kv)
            summary.append(m)
    with stats_path.open("w", newline="", encoding="utf-8-sig") as fp:
        fields = ["label", "tau_s", "kh_q16", "kv_q16", "desktop_rel",
                  "desktop_err", "return_rel", "return_pp", "ground_vz_mean",
                  "ground_vz_pp", "desk_vz_mean", "desk_vz_pp",
                  "ret_vz_mean", "ret_vz_pp"]
        w = csv.DictWriter(fp, fieldnames=fields)
        w.writeheader()
        for m in summary:
            w.writerow({k: (f"{m[k]:.6f}" if isinstance(m[k], float) else m[k])
                        for k in fields})
    print(f"detail: {out}")
    print(f"stats : {stats_path}")
    print(f"bias_mps2={bias:.6f} h0_q16={h0}")
    for m in summary:
        print(f"{m['label']}: tau={m['tau_s']} kh={m['kh_q16']} kv={m['kv_q16']} "
              f"desktop={m['desktop_rel']:.3f} err={m['desktop_err']:.3f} "
              f"return={m['return_rel']:.3f} pp={m['return_pp']:.3f} "
              f"vz_g={m['ground_vz_mean']:.3f}/{m['ground_vz_pp']:.3f} "
              f"vz_d={m['desk_vz_mean']:.3f}/{m['desk_vz_pp']:.3f} "
              f"vz_r={m['ret_vz_mean']:.3f}/{m['ret_vz_pp']:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
