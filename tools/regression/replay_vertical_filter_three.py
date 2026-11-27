#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用现有 C 定点 VerticalFilter 回放原 AZ、三点中值、中值降权三组。"""
import csv
import math
import struct
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import replay_vertical_filter as base  # noqa: E402

ROOT = HERE.parents[1]
SYNC = ROOT / "data" / "logs" / "azhb_20261126_130906.csv"
IDLE = ROOT / "data" / "archive" / "az_sample_20261127" / "azs1_idle_base_060.bin"
MOTOR = ROOT / "data" / "archive" / "az_sample_20261127" / "azs1_motor_base_190.bin"
OUT = ROOT / "data" / "logs" / "azhb_threeway_replay.csv"
Q16 = 65536


def median3(v):
    return sorted(v[-3:])[1] if len(v) >= 3 else v[-1]


def gains_for_tau(tau_s, period_s):
    lam = math.exp(-period_s / tau_s)
    return round((1.0 - lam * lam) * Q16), round((1.0 - lam) ** 2 / period_s * Q16)


def apply_scheme(events, name, bias):
    out, hist, w = [], [], 1.0
    for e in events:
        e = dict(e)
        if e["kind"] == "AZ" and e["valid"]:
            # 预处理前先扣同一开机静置零偏。
            a = e["value"] / 1000.0 - bias
            hist.append(a)
            med = median3(hist)
            if name == "raw":
                used, ww = a, 1.0
            elif name == "median":
                used, ww = med, 1.0
            else:
                used, ww = med * w, w
                if abs(a - med) > 1.2:
                    w = max(0.15, w * 0.7)
                else:
                    w = min(1.0, w * 1.05)
            # 写入 C 前按 Q16 m/s² 量化，CSV 保留同一整数。
            q = round(used * 65536)
            e["value"] = q
            e["az_q16"] = q
            e["used"] = q / 65536
            e["weight"] = ww
        out.append(e)
    return out


def run_c(exe, h0, events, kh, kv):
    import os
    import subprocess
    fd, name = tempfile.mkstemp(suffix=".csv", prefix="vf3_")
    os.close(fd)
    norm = Path(name)
    with norm.open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        for e in events:
            if not e["valid"]:
                continue
            if e["kind"] == "AZ":
                wr.writerow([e["tick"], "AZ", e["value"], 0, e["seq"], 1])
            elif e["kind"] == "HB":
                wr.writerow([e["tick"], "HB", round(e["value"] / 1000.0 * Q16),
                             0, e["seq"], 1])
    proc = subprocess.run([str(exe), str(kh), str(kv), str(h0), str(norm)],
                          check=True, text=True, capture_output=True)
    try:
        norm.unlink()
    except OSError:
        pass
    return list(csv.DictReader(proc.stdout.splitlines()))


def run_scheme(exe, h0, events, name, bias, kh, kv):
    ev = apply_scheme(events, name, bias)
    by = {(int(r["tick"]), r["kind"], int(r["seq"])): r
          for r in run_c(exe, h0, ev, kh, kv)}
    out = []
    for e in ev:
        r = by.get((e["tick"], e["kind"], e["seq"]))
        if r:
            out.append({"scheme": name, "t": e["rel_s"], "kind": e["kind"],
                        "seq": e["seq"], "az_q16": e.get("az_q16", ""),
                        "az_used_mps2": e.get("used", ""),
                        "weight": e.get("weight", ""),
                        "h": int(r["hA_q16"]) / Q16,
                        "vz": int(r["vzA_q16"]) / Q16})
    return out


def ring_vals(path):
    b = path.read_bytes()
    head, count = struct.unpack_from("<HH", b, 48)
    out = []
    for k in range(count):
        idx = (head - count + k) % 64
        tick, raw, pre, post, az = struct.unpack_from("<Ihhhh", b, 0x44 + idx * 12)
        out.append((tick, float(az) / 1000.0))
    return out


def short_stats(exe, path, name, bias, kh, kv):
    ev = []
    for i, (tick, a) in enumerate(ring_vals(path)):
        ev.append({"tick": tick, "kind": "AZ", "seq": i, "valid": 1,
                   "value": round(a * 1000), "rel_s": i * 0.005})
    ev = apply_scheme(ev, name, bias)
    v = [int(r["vzA_q16"]) / Q16 for r in run_c(exe, 0, ev, kh, kv)]
    return v[-1], max(abs(x) for x in v)



def dimension_test(exe):
    # 通过实际 Python→C 入口验证 Q16 量纲。
    ev = []
    for i in range(200):
        ev.append({"tick": i * 120000, "kind": "AZ", "seq": i, "valid": 1,
                   "value": round(1000.0 * 65536 / 1000)})
    rows = run_c(exe, 0, ev, 32768, 32768)
    vz = int(rows[-1]["vzA_q16"]) / Q16
    qneg = round(-17.0 * 65536 / 1000)
    ok = abs(vz - 1.0) < 0.02 and qneg == -1114
    print("DIM %s: +1m/s2 1s -> vz=%.4f, -17mm/s2 -> q16=%d" %
          ("PASS" if ok else "FAIL", vz, qneg))
    if not ok:
        raise SystemExit(1)

def main():
    events = base.load_events(SYNC)
    az = [e for e in events if e["kind"] == "AZ" and e["valid"]
          and 5.0 <= e["rel_s"] < 25.0]
    bias = sum(e["value"] / 1000.0 for e in az) / len(az)
    hb = [e for e in events if e["kind"] == "HB" and e["valid"]]
    start = max((e for e in hb if e["rel_s"] <= 25.0), key=lambda e: e["rel_s"])
    h0 = round(start["value"] / 1000.0 * Q16)
    events = [e for e in events if e["u"] >= start["u"] and e is not start]
    hb_t = sorted(e["rel_s"] for e in hb)
    period = sorted(hb_t[i] - hb_t[i - 1] for i in range(1, len(hb_t)))[len(hb_t) // 2]
    kh, kv = gains_for_tau(2.0, period)
    exe = Path(tempfile.mkdtemp(prefix="vf3_")) / "vf.exe"
    base.compile_cli(exe)
    dimension_test(exe)

    all_rows = []
    for name in ("raw", "median", "adaptive"):
        all_rows.extend(run_scheme(exe, h0, events, name, bias, kh, kv))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        wr = csv.DictWriter(f, fieldnames=["scheme", "t", "kind", "seq",
                                           "az_q16", "az_used_mps2",
                                           "weight", "h", "vz"])
        wr.writeheader()
        wr.writerows(all_rows)

    print("bias_mps2=%.6f h0=%.3f hb_period_s=%.4f kh_q16=%d kv_q16=%d" %
          (bias, h0 / Q16, period, kh, kv))
    for name in ("raw", "median", "adaptive"):
        print("--", name)
        for label, a, b in (("ground", 46, 53), ("desktop", 57, 68),
                            ("return", 75, 90)):
            vz = [r["vz"] for r in all_rows if r["scheme"] == name
                  and r["kind"] == "AZ" and a <= r["t"] < b]
            hs = [r["h"] for r in all_rows if r["scheme"] == name
                  and r["kind"] == "HB" and a <= r["t"] < b]
            m = sum(vz) / len(vz)
            sd = math.sqrt(sum((x - m) ** 2 for x in vz) / len(vz))
            print("  %-7s vz_mean=%.4f vz_sd=%.4f h=%.3f" %
                  (label, m, sd, sum(hs) / len(hs)))
        print("  short idle: endDv=%.3f maxDv=%.3f" %
              short_stats(exe, IDLE, name, 0.0, kh, kv))
        print("  short motor:endDv=%.3f maxDv=%.3f" %
              short_stats(exe, MOTOR, name, 0.0, kh, kv))
    print("csv=", OUT)


if __name__ == "__main__":
    main()
