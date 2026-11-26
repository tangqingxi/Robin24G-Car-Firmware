#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""高度漂移诊断：解析 HBV/VF 文本行，保存 CSV 并驱动三曲线窗口。"""
import csv
import datetime
import os
import queue
import threading
import time

CSV_FIELDS = ["recv_s", "recv_epoch", "rel_s", "kind", "tick", "seq",
              "hb_m", "h_m", "vz_mps", "az_mps2", "bias_m", "ready", "valid",
              "raw_pressure", "comp_pressure", "temp_raw", "temp_tick",
              "not_ready", "read_fail", "defer_count"]


def make_csv_path(explicit):
    if explicit:
        return explicit
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(r"E:\泡沫纸飞机\code\data\logs", f"vf_{stamp}.csv")


class TickClock:
    def __init__(self):
        self.last = None
        self.unwrapped = 0
        self.base = None

    def add(self, raw):
        raw = int(raw) & 0xFFFFFFFF
        if self.last is None:
            self.unwrapped = raw
        else:
            d = (raw - self.last + 0x80000000) & 0xFFFFFFFF
            d -= 0x80000000
            self.unwrapped += d
        self.last = raw
        if self.base is None:
            self.base = self.unwrapped
        return (self.unwrapped - self.base) / 24000000.0


def parse_line(line):
    line = line.strip()
    if not line or line.startswith("kind,"):
        return None
    parts = line.split(",")
    if len(parts) != 17 or parts[0] not in ("HBV", "VF"):
        return None
    try:
        v = [int(x) for x in parts[1:]]
    except ValueError:
        return None
    return {"kind": parts[0], "tick": v[0], "seq": v[1],
            "hb_m": v[2] / 1000.0, "h_m": v[3] / 65536.0,
            "vz_mps": v[4] / 65536.0, "az_mps2": v[5] / 65536.0,
            "bias_m": v[6] / 65536.0, "ready": v[7], "valid": v[8],
            "raw_pressure": v[9], "comp_pressure": v[10],
            "temp_raw": v[11], "temp_tick": v[12],
            "not_ready": v[13], "read_fail": v[14],
            "defer_count": v[15]}


class VfWorker(threading.Thread):
    def __init__(self, source, csv_path, sample_queue, duration):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = csv_path
        self.sample_queue = sample_queue
        self.duration = duration
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.error = None
        self.clock = TickClock()
        self.start_time = time.time()

    def stop(self):
        self.stop_event.set()

    def run(self):
        buf = b""
        os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
        try:
            with open(self.csv_path, "w", newline="", encoding="utf-8-sig") as fp:
                w = csv.DictWriter(fp, fieldnames=CSV_FIELDS)
                w.writeheader()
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
                        w.writerow(rec)
                        self.records += 1
                        try:
                            self.sample_queue.put_nowait(rec)
                        except queue.Full:
                            pass
        except Exception as exc:
            self.error = str(exc)
        finally:
            try:
                self.source.close()
            except Exception:
                pass


class SimVfSource:
    def __init__(self):
        self.t0 = time.time()
        self.tick = 0xFFFFF000
        self.n = 0

    def read(self):
        now = time.time()
        target = int((now - self.t0) * 200)
        if target <= self.n:
            time.sleep(0.005)
            return b""
        out = []
        while self.n < target:
            self.tick = (self.tick + 120000) & 0xFFFFFFFF
            t = self.n / 200.0
            h = int((-200 + 50 * (t % 5)) / 1000 * 65536)
            vz = int((-0.02 + 0.01 * (t % 3)) * 65536)
            az = int(40 * 65536)
            if self.n % 20 == 0:
                out.append(f"VF,{self.tick},0,0,{h},{vz},{az},0,1,1,0,0,0,0,0,0,0")
            if self.n % 200 == 0:
                out.append(f"HBV,{self.tick},{self.n // 200},-200,{h},{vz},{az},0,1,1,1000,1000,100000,{self.tick},0,0,0")
            self.n += 1
        return ("\n".join(out) + "\n").encode("ascii")

    def close(self):
        pass


def run_vf(args, SerialSource, pick_port):
    path = make_csv_path(args.csv)
    source = SimVfSource() if args.simulate else SerialSource(pick_port(args.port), 115200)
    q = queue.Queue(maxsize=10000)
    worker = VfWorker(source, path, q, args.duration)
    print(f"VF/HB CSV：{path}")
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
        print(f"VF/HB CSV：{path}，{worker.records} 条")
        return
    from vf_plot import VfPlot
    worker.start()
    VfPlot(worker, path, args.window).run()
    print(f"VF/HB CSV：{path}，{worker.records} 条")
