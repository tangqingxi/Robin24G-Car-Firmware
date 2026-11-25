#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AZ/HB/ST 串口记录解析、CSV 保存和双曲线窗口。

由 uart_sensor_monitor.py --azhb 调用；也复用其 SerialSource/pick_port。
"""
import csv
import datetime
import os
import queue
import threading
import time
from collections import deque

import numpy as np

CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "kind", "tick", "seq",
    "value", "valid", "att_ready", "imu_valid", "zero_ready",
    "pwm_max", "full_max", "remain_min", "missed",
    "az_drop", "hb_drop", "tx_drop",
]


def make_csv_path(explicit):
    if explicit:
        return explicit
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(r"E:\泡沫纸飞机\code\data\logs", f"azhb_{stamp}.csv")


class TickClock:
    """把 32 位板端 tick 展开成连续时间，处理回绕。"""

    def __init__(self):
        self.last_raw = None
        self.unwrapped = 0
        self.base = None

    def add(self, raw):
        raw = int(raw) & 0xFFFFFFFF
        if self.last_raw is None:
            self.unwrapped = raw
        else:
            delta = (raw - self.last_raw + 0x80000000) & 0xFFFFFFFF
            delta -= 0x80000000
            self.unwrapped += delta
        self.last_raw = raw
        if self.base is None:
            self.base = self.unwrapped
        return (self.unwrapped - self.base) / 24000000.0


def parse_line(line):
    """返回记录 dict；表头、空行和残缺行返回 None。"""
    line = line.strip()
    if not line or line.startswith("kind,"):
        return None
    parts = line.split(",")
    if len(parts) != 15 or parts[0] not in ("AZ", "HB", "ST"):
        return None
    try:
        vals = [int(x) for x in parts[1:]]
    except ValueError:
        return None
    return {
        "kind": parts[0],
        "tick": vals[0],
        "seq": vals[1],
        "value": vals[2],
        "valid": vals[3],
        "att_ready": vals[4],
        "imu_valid": vals[5],
        "zero_ready": vals[6],
        "pwm_max": vals[7],
        "full_max": vals[8],
        "remain_min": vals[9],
        "missed": vals[10],
        "az_drop": vals[11],
        "hb_drop": vals[12],
        "tx_drop": vals[13],
    }


class AzHbWorker(threading.Thread):
    def __init__(self, source, csv_path, sample_queue, duration):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = csv_path
        self.sample_queue = sample_queue
        self.duration = duration
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.clock = TickClock()
        self.error = None
        self.start_time = time.time()

    def stop(self):
        self.stop_event.set()

    def run(self):
        buf = b""
        os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
        try:
            with open(self.csv_path, "w", newline="", encoding="utf-8-sig") as fp:
                writer = csv.DictWriter(fp, fieldnames=CSV_FIELDS)
                writer.writeheader()
                while not self.stop_event.is_set():
                    if self.duration and time.time() - self.start_time >= self.duration:
                        break
                    chunk = self.source.read()
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode("ascii", errors="replace").strip()
                        rec = parse_line(line)
                        if rec is None:
                            if line and not line.startswith("kind,"):
                                self.bad += 1
                            continue
                        rec["recv_s"] = round(time.time() - self.start_time, 6)
                        rec["recv_epoch"] = round(time.time(), 3)
                        rec["rel_s"] = round(self.clock.add(rec["tick"]), 6)
                        writer.writerow(rec)
                        self.records += 1
                        try:
                            self.sample_queue.put_nowait(rec)
                        except queue.Full:
                            pass
        except Exception as exc:  # 串口异常交给界面显示
            self.error = str(exc)
        finally:
            try:
                self.source.close()
            except Exception:
                pass


class SimAzHbSource:
    """无硬件模拟源；tick 从接近回绕处开始。"""

    def __init__(self):
        self.t0 = time.time()
        self.n = 0
        self.tick = 0xFFFFF000
        self.out = b""

    def read(self):
        now = time.time()
        target = int((now - self.t0) * 200)
        if target <= self.n:
            time.sleep(0.005)
            return b""
        lines = []
        while self.n < target:
            self.tick = (self.tick + 120000) & 0xFFFFFFFF
            t = self.n / 200.0
            # 用一段无效区和一段缺样区验证断点。
            valid = 0 if (2.0 <= t < 2.5 or 5.0 <= t < 5.3) else 1
            value = int(1000 * np.sin(2 * np.pi * 0.4 * t)) if valid else 0
            if not (4.0 <= t < 4.2):
                lines.append(f"AZ,{self.tick},{self.n}, {value},{valid},1,1,0,0,0,0,0,0,0,0")
            if self.n % 200 == 0:
                hb = int(-200 + 400 * (t % 3) / 3)
                lines.append(f"HB,{self.tick},{(self.n // 200) + 1},{hb},1,0,0,1,0,0,0,0,0,0,0")
            if self.n % 200 == 0:
                lines.append(f"ST,{self.tick},0,0,0,0,0,0,1000,1200,30000,0,0,0,0")
            self.n += 1
        self.out = ("\n".join(lines) + "\n").encode("ascii")
        return self.out

    def close(self):
        pass


def run_azhb(args, SerialSource, pick_port):
    csv_path = make_csv_path(args.csv)
    if args.simulate:
        source = SimAzHbSource()
    else:
        source = SerialSource(pick_port(args.port), 115200)
    sample_queue = queue.Queue(maxsize=5000)
    worker = AzHbWorker(source, csv_path, sample_queue, args.duration)
    print(f"AZ/HB CSV：{csv_path}")
    print("提示：AZ 约 200 Hz，HB 约 1 Hz；NED 向下为正。")
    if args.no_plot:
        worker.start()
        try:
            while worker.is_alive():
                time.sleep(0.2)
                if args.duration and time.time() - worker.start_time >= args.duration:
                    break
                if worker.error:
                    break
        finally:
            worker.stop()
            worker.join(timeout=2.0)
        print(f"AZ/HB CSV：{csv_path}，{worker.records} 条")
        return

    from azhb_plot import AzHbPlot
    worker.start()
    monitor = AzHbPlot(worker, csv_path, args.window)
    monitor.run()
    print(f"AZ/HB CSV：{csv_path}，{worker.records} 条")
