#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""气压采样率/控制时序诊断串口采集。

只解析 BaroRateDiag 的 BR/BE/BC/BF 帧，写一张宽 CSV；不做平滑或绘图。
"""
import argparse
import csv
import serial
import time
from datetime import datetime
from pathlib import Path

CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "kind", "tick", "seq",
    "cfg_hz", "elapsed_ms", "samples", "hb", "rate_x100", "median_ms",
    "max_ms", "dups", "flags",
    "prs_cfg", "tmp_cfg", "meas_cfg",
    "notready", "readfail", "defer", "retry", "retry_exhaust",
    "temp_updates",
    "full_max_us", "remain_min_us", "over5", "missed", "late_max_us",
    "uart_max_us",
    "ready_us", "press_us", "comp_us",
    "hb_mm", "h_mm", "vz_mm_s", "p_01pa", "pressure_tick", "dt_ms",
    "est_flags",
]


def _ints(parts, lo, hi):
    try:
        vals = [int(v) for v in parts[lo:hi]]
    except ValueError:
        return None
    return vals


def parse_rate_line(line):
    """BR,tick,seq,cfg,elapsed,samples,hb,rate_x100,median,max,dups,flags"""
    p = line.strip().split(",")
    if len(p) != 12 or p[0] != "BR":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = _ints(p, 3, 12)
    except ValueError:
        return None
    if vals is None or not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    cfg, elapsed, samples, hb, rate, median, maxms, dups, flags = vals
    return {"kind": "BR", "tick": tick, "seq": seq, "cfg_hz": cfg,
            "elapsed_ms": elapsed, "samples": samples, "hb": hb,
            "rate_x100": rate, "median_ms": median, "max_ms": maxms,
            "dups": dups, "flags": flags,
            "rate_cfg_hz": cfg, "rate_elapsed_ms": elapsed,
            "rate_samples": samples, "rate_hb": hb,
            "rate_median_ms": median, "rate_max_ms": maxms,
            "rate_dups": dups}


def parse_error_line(line):
    """BE,tick,seq,notready,readfail,defer,retry,retry_exhaust,temp,flags"""
    p = line.strip().split(",")
    if len(p) != 10 or p[0] != "BE":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = _ints(p, 3, 10)
    except ValueError:
        return None
    if vals is None or not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    nr, rf, df, rt, rx, tu, flags = vals
    return {"kind": "BE", "tick": tick, "seq": seq, "notready": nr,
            "readfail": rf, "defer": df, "retry": rt,
            "retry_exhaust": rx, "temp_updates": tu, "flags": flags}


def parse_control_line(line):
    """BC,tick,seq,prs_cfg,tmp_cfg,meas_cfg,full,remain,over5,missed,late,uart,flags"""
    p = line.strip().split(",")
    if len(p) != 13 or p[0] != "BC":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = _ints(p, 3, 13)
    except ValueError:
        return None
    if vals is None or not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    prs, tmp, meas, full, remain, over5, missed, late, uart, flags = vals
    return {"kind": "BC", "tick": tick, "seq": seq, "prs_cfg": prs,
            "tmp_cfg": tmp, "meas_cfg": meas, "full_max_us": full,
            "remain_min_us": remain, "over5": over5, "over5ms": over5,
            "missed": missed, "late_max_us": late,
            "uart_max_us": uart, "flags": flags}


def parse_est_line(line):
    """B6,tick_hex,seq,pwm0..3,hb_mm,h_mm,vz_mm_s,p_01pa,pressure_tick_hex,dt_ms,flags"""
    p = line.strip().split(",")
    if len(p) != 14 or p[0] != "B6":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        pwm = [int(v) for v in p[3:7]]
        hb = int(p[7])
        h = int(p[8])
        vz = int(p[9])
        press = int(p[10])
        ptick = int(p[11], 16)
        dt = int(p[12])
        flags = int(p[13])
    except ValueError:
        return None
    if (not (0 <= tick <= 0xFFFFFFFF) or seq < 0
            or any(not (0 <= v <= 1000) for v in pwm)
            or not (0 <= ptick <= 0xFFFFFFFF)
            or not (0 <= flags <= 0xFF)):
        return None
    return {"kind": "B6", "tick": tick, "seq": seq,
            "pwm0": pwm[0], "pwm1": pwm[1], "pwm2": pwm[2], "pwm3": pwm[3],
            "hb_mm": hb, "h_mm": h, "vz_mm_s": vz,
            "p_01pa": press, "pressure_tick": ptick,
            "dt_ms": dt, "est_flags": flags, "flags": flags,
            "valid": flags}


def parse_k3_line(line):
    """K6 诊断帧，支持纯 P（17 列）、锁存油门串级（20 列）和
    悬停 166 串级（22 列）三种格式。

    纯 P：
      K6,tick,seq,mode,exit,reject,flags,target_mm,h_mm,vz_mm_s,
      trim,base_thr,req_thr,pwm0..3
    锁存油门串级：
      K6,tick,seq,mode,exit,reject,flags,target_mm,target_vz_up_mm_s,
      h_mm,vz_mm_s,trim,base_thr,base_pwm,req_thr,limit_flags,pwm0..3
    悬停 166 串级：在上面的 limit_flags 后增加 hover_pwm 和 offset，
      再接 pwm0..3。
    串级目标垂速在固件里已转成向上为正，与 B6/界面一致。
    """
    p = line.strip().split(",")
    if p[0] != "K6" or len(p) not in (17, 20, 22):
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        mode = int(p[3])
        exit_reason = int(p[4])
        reject = int(p[5])
        flags = int(p[6])
        target = int(p[7])
        hover_pwm = None
        offset = None
        if len(p) == 17:
            target_vz = None
            height = int(p[8])
            vz = int(p[9])
            trim = int(p[10])
            base = int(p[11])
            base_pwm = None
            req = int(p[12])
            limit = None
            pwm = [int(v) for v in p[13:17]]
        else:
            target_vz = int(p[8])
            height = int(p[9])
            vz = int(p[10])
            trim = int(p[11])
            base = int(p[12])
            base_pwm = int(p[13])
            req = int(p[14])
            limit = int(p[15])
            if len(p) == 22:
                hover_pwm = int(p[16])
                offset = int(p[17])
                pwm = [int(v) for v in p[18:22]]
            else:
                pwm = [int(v) for v in p[16:20]]
    except ValueError:
        return None
    if (not (0 <= tick <= 0xFFFFFFFF) or seq < 0
            or not (0 <= mode <= 2) or not (0 <= flags <= 0x0F)
            or any(not (0 <= v <= 1000) for v in pwm)
            or not (-1000 <= trim <= 1000)
            or not (-1000 <= base <= 1000)
            or not (-1000 <= req <= 1000)):
        return None
    rec = {"kind": "K6", "tick": tick, "seq": seq,
           "k3_mode": mode, "k3_exit": exit_reason, "k3_reject": reject,
           "k3_flags": flags, "k3_target_mm": target, "k3_h_mm": height,
           "k3_vz_mm_s": vz, "k3_trim": trim, "k3_base_thr": base,
           "k3_req_thr": req,
           "pwm0": pwm[0], "pwm1": pwm[1], "pwm2": pwm[2], "pwm3": pwm[3]}
    if len(p) >= 20:
        if (not (0 <= base_pwm <= 1000) or not (0 <= limit <= 0x3F)):
            return None
        # K6 的目标垂速已由固件转成向上为正，与 B6/界面一致。
        rec["k3_target_vz_up_mm_s"] = target_vz
        rec["k3_base_pwm"] = base_pwm
        rec["k3_limit_flags"] = limit
    if len(p) == 22:
        if (not (0 <= hover_pwm <= 1000)
                or not (-1000 <= offset <= 1000)):
            return None
        rec["k3_hover_pwm"] = hover_pwm
        rec["k3_offset"] = offset
    return rec


def parse_phase_line(line):
    """BF,tick,seq,ready_us,press_us,temp_us,comp_us,uart_us,full_us,flags"""
    p = line.strip().split(",")
    if len(p) != 10 or p[0] != "BF":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = _ints(p, 3, 10)
    except ValueError:
        return None
    if vals is None or not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    ready, press, temp, comp, uart, full, flags = vals
    return {"kind": "BF", "tick": tick, "seq": seq, "ready_us": ready,
            "press_us": press, "temp_us": temp, "comp_us": comp,
            "uart_max_us": uart, "full_max_us": full, "flags": flags}


def parse_line(line):
    if line.startswith("BR,"):
        return parse_rate_line(line)
    if line.startswith("BE,"):
        return parse_error_line(line)
    if line.startswith("BC,"):
        return parse_control_line(line)
    if line.startswith("BF,"):
        return parse_phase_line(line)
    if line.startswith("B6,"):
        return parse_est_line(line)
    return None


class RateCsv:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.fp = open(self.path, "w", newline="", encoding="utf-8-sig")
        self.writer = csv.DictWriter(self.fp, fieldnames=CSV_FIELDS)
        self.writer.writeheader()
        self.start = time.time()
        self.last_tick = None
        self.last_rel = 0.0
        self.clock_offset = 0.0
        self.last = {}

    def close(self):
        self.fp.close()

    def write(self, rec):
        now = time.time()
        tick = rec["tick"]
        if self.last_tick is not None and tick < self.last_tick:
            self.clock_offset += 1 << 32
        self.last_tick = tick
        rel = (self.clock_offset + tick) / 24_000_000.0
        self.last_rel = rel
        row = {k: "" for k in CSV_FIELDS}
        row.update({"recv_s": round(now - self.start, 6),
                    "recv_epoch": round(now, 3),
                    "rel_s": round(rel, 6),
                    "tick": tick, "seq": rec["seq"], "kind": rec["kind"]})
        for k, v in rec.items():
            if k in row and k not in ("kind", "tick", "seq"):
                row[k] = v
        self.writer.writerow(row)
        self.last[rec["kind"]] = rec


def summary(csv_obj):
    br = csv_obj.last.get("BR")
    bc = csv_obj.last.get("BC")
    bf = csv_obj.last.get("BF")
    be = csv_obj.last.get("BE")
    lines = []
    if br:
        lines.append(
            f"配置 {br['cfg_hz']} Hz，实际 {br['rate_x100']/100:.2f} Hz，"
            f"样本 {br['samples']}，HB {br['hb']}，"
            f"间隔中位/最大 {br['median_ms']}/{br['max_ms']} ms")
    if bc:
        lines.append(
            f"控制最长 {bc['full_max_us']} us，最小余量 "
            f"{bc['remain_min_us']} us，超 5ms {bc['over5']} 拍，"
            f"漏拍 {bc['missed']}，最晚 {bc['late_max_us']} us")
    if bf:
        lines.append(
            f"阶段最长：就绪 {bf['ready_us']}，压力 {bf['press_us']}，"
            f"温度 {bf['temp_us']}，温补 {bf['comp_us']}，"
            f"串口 {bf['uart_max_us']} us")
    if be:
        lines.append(
            f"未就绪 {be['notready']}，读失败 {be['readfail']}，"
            f"延后 {be['defer']}，重试成功 {be['retry']}，"
            f"重试耗尽 {be['retry_exhaust']}")
    b6 = csv_obj.last.get("B6")
    if b6:
        lines.append(
            f"纯气压 HB {b6['hb_mm']} mm，高度 {b6['h_mm']} mm，"
            f"垂速 {b6['vz_mm_s']} mm/s，PWM "
            f"{b6['pwm0']}/{b6['pwm1']}/{b6['pwm2']}/{b6['pwm3']}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=int, default=90)
    ap.add_argument("--csv", default="")
    args = ap.parse_args()
    out = args.csv or str(Path("data/logs") / (
        f"baro_rate_{datetime.now():%Y%m%d_%H%M%S}.csv"))
    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    csv_obj = RateCsv(out)
    end = time.time() + args.duration
    print(f"采集 {out}，{args.duration} s …")
    try:
        while time.time() < end:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()
            rec = parse_line(line)
            if rec:
                csv_obj.write(rec)
    except KeyboardInterrupt:
        print("\n已提前结束采集，正在保存记录。")
    finally:
        ser.close()
        csv_obj.close()
    print(summary(csv_obj))
    print(f"CSV: {out}")


if __name__ == "__main__":
    main()
