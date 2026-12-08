#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""联合台架诊断采集：YBS 偏航零偏样本 + YBA 分配计时统计。

用法：
  python tools\\uart_sensor_monitor.py --yaw-bench --port COM14

CSV 默认写入仓库根目录 data/logs/，文件名 yaw_bench_年月日_时分秒.csv。
同一份 CSV 用 kind 列区分 YBS 和 YBA；不适用的字段留空。
所有时间统计单位为 µs，PWM 为实际输出，陀螺为原始 LSB 和 Q10 rad/s。
"""

import csv
import datetime
import time
from pathlib import Path

CSV_FIELDS = [
    "recv_s", "recv_epoch", "kind", "tick", "seq", "mode", "phase",
    "stable", "setpoint", "pwm0", "pwm1", "pwm2", "pwm3",
    "gyro_z_raw", "gyro_z_q10", "yaw_target_q10", "temp_valid", "temp_raw",
    "limited", "s_rp_q15", "s_yaw_q15", "segment",
    "win_n", "alloc_mean_us", "alloc_max_us", "tick_mean_us", "tick_max_us",
    "unsat_alloc_max_us", "sat_alloc_max_us",
    "unsat_tick_max_us", "sat_tick_max_us",
    "sat_ticks", "sat_max_run", "seg1_ticks", "seg2_ticks",
    "uart_drop", "missed_ticks", "base_pwm",
    "valid_n", "gyro_z_raw_mean", "gyro_z_q10_mean",
    "run_state", "seq_step", "seq_total", "step_mask", "missing_mask",
    "over5ms_ticks", "deadline_miss_ticks",
]

# YBS/YBA 字段数（含帧头）；旧帧新字段留空。
YBS_FIELDS_OLD = 16
YBS_FIELDS_MEANS = 19
YBS_FIELDS_NEW = 24
YBA_FIELDS_OLD = 24
YBA_FIELDS_PWM = 29
YBA_FIELDS_NEW = 31


def _dec(value):
    """空值或 '-' 返回 None，其余按十进制解析。"""
    if value is None or value == "" or value == "-":
        return None
    return int(value, 10)


def parse_yaw_bench_line(line):
    """解析一行 YBS/YBA；非诊断帧或字段不完整时返回 None。

    YBS：tick 为 8 位十六进制，其余为十进制；温度不可用时 temp 为 '-'。
    YBA：时间为 µs，计数为累计值。
    """
    parts = line.strip().split(",")
    if not parts:
        return None
    kind = parts[0]
    try:
        if kind == "YBS":
            if len(parts) not in (YBS_FIELDS_OLD, YBS_FIELDS_MEANS,
                                  YBS_FIELDS_NEW):
                return None
            rec = {
                "kind": "YBS",
                "tick": int(parts[1], 16),
                "seq": int(parts[2], 10),
                "mode": int(parts[3], 10),
                "phase": int(parts[4], 10),
                "stable": int(parts[5], 10),
                "setpoint": int(parts[6], 10),
                "pwm0": int(parts[7], 10),
                "pwm1": int(parts[8], 10),
                "pwm2": int(parts[9], 10),
                "pwm3": int(parts[10], 10),
                "gyro_z_raw": int(parts[11], 10),
                "gyro_z_q10": int(parts[12], 10),
                "yaw_target_q10": int(parts[13], 10),
                "temp_valid": int(parts[14], 10),
                "temp_raw": _dec(parts[15]),
            }
            if len(parts) >= YBS_FIELDS_MEANS:
                rec.update({
                    "valid_n": int(parts[16], 10),
                    "gyro_z_raw_mean": int(parts[17], 10),
                    "gyro_z_q10_mean": int(parts[18], 10),
                })
            if len(parts) == YBS_FIELDS_NEW:
                rec.update({
                    "run_state": int(parts[19], 10),
                    "seq_step": int(parts[20], 10),
                    "seq_total": int(parts[21], 10),
                    "step_mask": int(parts[22], 10),
                    "missing_mask": int(parts[23], 10),
                })
            return rec
        if kind == "YBA":
            if len(parts) not in (YBA_FIELDS_OLD, YBA_FIELDS_PWM,
                                  YBA_FIELDS_NEW):
                return None
            rec = {
                "kind": "YBA",
                "tick": int(parts[1], 16),
                "seq": int(parts[2], 10),
                "mode": int(parts[3], 10),
                "phase": int(parts[4], 10),
                "limited": int(parts[5], 10),
                "s_rp_q15": int(parts[6], 10),
                "s_yaw_q15": int(parts[7], 10),
                "segment": int(parts[8], 10),
                "win_n": int(parts[9], 10),
                "alloc_mean_us": int(parts[10], 10),
                "alloc_max_us": int(parts[11], 10),
                "tick_mean_us": int(parts[12], 10),
                "tick_max_us": int(parts[13], 10),
                "unsat_alloc_max_us": int(parts[14], 10),
                "sat_alloc_max_us": int(parts[15], 10),
                "unsat_tick_max_us": int(parts[16], 10),
                "sat_tick_max_us": int(parts[17], 10),
                "sat_ticks": int(parts[18], 10),
                "sat_max_run": int(parts[19], 10),
                "seg1_ticks": int(parts[20], 10),
                "seg2_ticks": int(parts[21], 10),
                "uart_drop": int(parts[22], 10),
                "missed_ticks": int(parts[23], 10),
            }
            if len(parts) >= YBA_FIELDS_PWM:
                rec.update({
                    "base_pwm": int(parts[24], 10),
                    "pwm0": int(parts[25], 10),
                    "pwm1": int(parts[26], 10),
                    "pwm2": int(parts[27], 10),
                    "pwm3": int(parts[28], 10),
                })
            if len(parts) == YBA_FIELDS_NEW:
                rec.update({
                    "over5ms_ticks": int(parts[29], 10),
                    "deadline_miss_ticks": int(parts[30], 10),
                })
            return rec
    except (ValueError, IndexError):
        return None
    return None


def default_csv_path():
    """默认 CSV：仓库根目录 data/logs/yaw_bench_年月日_时分秒.csv。"""
    root = Path(__file__).resolve().parent.parent
    out_dir = root / "data" / "logs"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return out_dir / f"yaw_bench_{stamp}.csv"


def run_yaw_bench(args, serial_source, pick_port):
    """串口采集 YBS/YBA，写同一份 CSV；无需绘图，Ctrl+C 退出。"""
    if args.simulate:
        raise SystemExit("--yaw-bench 不支持 --simulate")
    port = pick_port(args.port)
    source = serial_source(port, args.baud)
    csv_path = Path(args.csv) if args.csv else default_csv_path()
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    start = time.time()
    last_status = 0.0
    rows = 0
    ybs = 0
    yba = 0
    buf = b""

    print(f"偏航零偏/分配诊断采集：{port} {args.baud} 8N1")
    print(f"CSV：{csv_path}")
    print("上锁时按微调键：关→偏航零偏→饱和性能→关；再按低杆解锁开始实验。")
    print("Ctrl+C 结束。")
    try:
        with open(csv_path, "w", newline="", encoding="utf-8-sig") as fp:
            writer = csv.DictWriter(fp, fieldnames=CSV_FIELDS, restval="")
            writer.writeheader()
            while True:
                if args.duration and time.time() - start >= args.duration:
                    break
                data = source.read()
                if not data:
                    continue
                buf += data
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", errors="replace").strip()
                    rec = parse_yaw_bench_line(line)
                    if rec is None:
                        continue
                    now = time.time()
                    rec["recv_s"] = f"{now - start:.3f}"
                    rec["recv_epoch"] = f"{now:.3f}"
                    writer.writerow(rec)
                    fp.flush()
                    rows += 1
                    if rec["kind"] == "YBS":
                        ybs += 1
                    else:
                        yba += 1
                    if now - last_status >= 1.0:
                        last_status = now
                        print(f"YBS {ybs} / YBA {yba} 条，最新 "
                              f"mode={rec.get('mode')} phase={rec.get('phase')}")
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
    print(f"完成：{rows} 条诊断帧，CSV：{csv_path}")
    return 0
