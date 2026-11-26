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
            if e["kind"] != kind or e["valid"] != 1 or not (a <= e["rel_s"] < b):
                continue
            r = by.get((e["tick"], e["kind"], e["seq"]))
            if r:
                out.append(int(r[key]) / Q16)
        return out
    def mean(v):
        return sum(v) / len(v) if v else float("nan")
    # 原始 hb 按 HB 样本；融合 h/vz 按有效 AZ 拍，保留 HB 修正之间的波动。
    hb_g = [e["value"] / 1000.0 for e in events
            if e["kind"] == "HB" and e["valid"] == 1 and 46 <= e["rel_s"] < 53]
    hb_d = [e["value"] / 1000.0 for e in events
            if e["kind"] == "HB" and e["valid"] == 1 and 57 <= e["rel_s"] < 68]
    hb_r = [e["value"] / 1000.0 for e in events
            if e["kind"] == "HB" and e["valid"] == 1 and 75 <= e["rel_s"] < 90]
    h_g = vals("AZ", 46, 53, hkey)
    h_d = vals("AZ", 57, 68, hkey)
    h_r = vals("AZ", 75, 90, hkey)
    vz_g = vals("AZ", 46, 53, vkey)
    vz_d = vals("AZ", 57, 68, vkey)
    vz_r = vals("AZ", 75, 90, vkey)
    return {
        "hb_ground": mean(hb_g), "hb_desktop": mean(hb_d), "hb_return": mean(hb_r),
        "hb_n": len(hb_g) + len(hb_d) + len(hb_r),
        "h_ground": mean(h_g), "h_desktop": mean(h_d), "h_return": mean(h_r),
        "h_n": len(h_g) + len(h_d) + len(h_r),
        "desktop_rel": mean(h_d) - mean(h_g),
        "desktop_err": mean(h_d) - mean(h_g) + 0.735,
        "return_rel": mean(h_r) - mean(h_g),
        "return_pp": (max(h_r) - min(h_r)) if h_r else float("nan"),
        "ground_h_pp": (max(h_g) - min(h_g)) if h_g else float("nan"),
        "ground_vz_mean": mean(vz_g),
        "ground_vz_pp": (max(vz_g) - min(vz_g)) if vz_g else float("nan"),
        "desk_vz_mean": mean(vz_d), "desk_vz_pp": (max(vz_d) - min(vz_d)) if vz_d else float("nan"),
        "ret_vz_mean": mean(vz_r), "ret_vz_pp": (max(vz_r) - min(vz_r)) if vz_r else float("nan"),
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

    groups = [("old_fixed", "", 32768, 32768)]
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
                    "h_m": f"{int(r['hB_q16'])/Q16:.6f}",
                    "vz_mps": f"{int(r['vzB_q16'])/Q16:.6f}",
                    "valid": r["validB"],
                })
            m = metrics(rows, use, "hB_q16", "vzB_q16")
            m.update(label=label, tau_s=tau, kh_q16=kh, kv_q16=kv)
            summary.append(m)
    with stats_path.open("w", newline="", encoding="utf-8-sig") as fp:
        fields = ["label", "tau_s", "kh_q16", "kv_q16", "hb_n", "h_n",
                  "hb_ground", "hb_desktop", "hb_return",
                  "h_ground", "h_desktop", "h_return",
                  "desktop_rel", "desktop_err", "return_rel", "return_pp",
                  "ground_h_pp", "ground_vz_mean", "ground_vz_pp",
                  "desk_vz_mean", "desk_vz_pp", "ret_vz_mean", "ret_vz_pp"]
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
