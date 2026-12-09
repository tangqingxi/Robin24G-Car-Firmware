#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""拆桨台架 FTB 文本帧记录：串口 → 终端 + data/logs/*.log。"""
import argparse
import datetime
import sys
import time
from pathlib import Path

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM14")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", help="日志路径；默认 data/logs/thrust_bench_*.log")
    args = ap.parse_args()
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out) if args.out else (
        Path(__file__).resolve().parent.parent / "data" / "logs" /
        f"thrust_bench_{stamp}.log")
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as exc:
        sys.exit(f"打开 {args.port} 失败：{exc}")
    print(f"{args.port} {args.baud} 8N1 → {out}", flush=True)
    buf = b""
    rows = 0
    try:
        with open(out, "w", encoding="utf-8") as fp:
            fp.write("# FTB：mode,armed,thr,yaw,pitch,roll,T,"
                     "tgt_roll,tgt_pitch,yaw_tgt_deg100,yaw_rate_tgt,"
                     "tgt_rate0..2,meas_rate0..2,tau0..2,limited,"
                     "pwm0..3,tmax_us,missed,uart_drop,"
                     "k3_evt,k3_prev_cn,k3_first_cn,k3_age_ms\n")
            fp.write("# FTA：armed,T_req,T_act,dT,tau_req0..2,"
                     "tau_act0..2,dtau0..2,sat_hi_mask,sat_lo_mask,"
                     "limited,estimate0..3\n")
            while True:
                data = ser.read(4096)
                if not data:
                    continue
                buf += data
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", errors="replace").strip()
                    if not (line.startswith("FTB,")
                            or line.startswith("FTA,")):
                        continue
                    fp.write(line + "\n")
                    fp.flush()
                    rows += 1
                    print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
    print(f"完成：{rows} 条 FTB/FTA，日志：{out}", flush=True)


if __name__ == "__main__":
    main()
