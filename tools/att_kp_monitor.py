#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""姿态估计 Kp 在线对比采集：ATTK 二进制帧 → 实时窗口 + CSV。

固件同时跑三组互补滤波姿态估计（Kp 不同），每帧给出三组四元数与角速度。
帧为小端结构体，按版本长度/字段递增：
  v1 91 B：含 tick、dt_us、valid、三轴加速度、三轴角速度、三组四元数、
           Kp、跳帧/UART 丢包计数、整拍最大耗时、序号
  v2 95 B：追加长间隔计数
  v3 104 B：追加四路 PWM 与解锁标志

字段单位与编码（在此集中说明）：
  tick        板端 24 MHz 计数（u32），用于计算采样间隔
  dt_us       相邻帧间隔（µs）
  ax/ay/az    加速度（mg，即 1/1000 g；1000 mg = 1 g = 9.80665 m/s²）
  gx/gy/gz    角速度（整数，1024 计数 = 1 rad/s ≈ 57.30 °/s）
  q*_w..z     四元数（32768 表示 1.0）
  kp*         姿态估计增益（32768 表示 1.0；本工具按 1/s 量纲标注）
  pwm*        电机 PWM 计数
  valid 位0/1/2 = 三组姿态有效，位3 = 本样本有效

用法：
  python tools\\uart_sensor_monitor.py --att-kp --port COM14
  python tools\\uart_sensor_monitor.py --att-kp --simulate --duration 10
"""
import csv
import datetime
import math
import struct
import time
from pathlib import Path

from bench_monitor import BaseMonitor, run_terminal

ROOT = Path(__file__).resolve().parent.parent
LOG_DIR = ROOT / "data" / "logs"

ATTK_MAGIC_V1 = b"ATK\x01"
ATTK_MAGIC_V2 = b"ATK\x02"
ATTK_LEN_V1 = 91
ATTK_LEN_V2 = 95
ATTK_HDR_V1 = "<4sIHB3h3h12i3i4H"
ATTK_HDR_V2 = "<4sIIB3h3h12i3i5H"
ATTK_MAGIC_V3 = b"ATK\x03"
ATTK_LEN_V3 = 104
ATTK_HDR_V3 = "<4sIIB3h3h12i3i5H4HB"
# 三组曲线的默认 Kp 标签、定点值和颜色；
# 定点值 32768 表示 1.0，因此 65536/196608/327680 分别对应 Kp=2.0/6.0/10.0。
# 收到帧后曲线标签会改用帧内实际上报的 Kp，这里的值只用于开窗时占位。
KP_GROUPS = (
    ("2.0", 65536, "#1f77b4"),
    ("6.0", 196608, "#2ca02c"),
    ("10.0", 327680, "#d62728"),
)

CSV_FIELDS = [
    "recv_s", "recv_epoch", "tick", "dt_us", "valid_mask",
    "sample_valid", "group0_valid", "group1_valid", "group2_valid",
    "acc_x_mg", "acc_y_mg", "acc_z_mg", "acc_g",
    "gyro_x_q10", "gyro_y_q10", "gyro_z_q10",
    "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
    "kp0_q15", "kp1_q15", "kp2_q15",
    "q0_w", "q0_x", "q0_y", "q0_z",
    "q1_w", "q1_x", "q1_y", "q1_z",
    "q2_w", "q2_x", "q2_y", "q2_z",
    "roll_0_deg", "pitch_0_deg",
    "roll_1_deg", "pitch_1_deg",
    "roll_2_deg", "pitch_2_deg",
    "skip", "uart_drop", "tick_max_us", "seq", "long_gaps",
    "frame_version", "armed", "pwm0", "pwm1", "pwm2", "pwm3",
]


def default_csv_path():
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return LOG_DIR / f"att_kp_{stamp}.csv"


def quat_q15_to_deg(q):
    """四元数（32768 表示 1.0）→ (roll, pitch)，单位 °，与机载姿态约定一致。"""
    w, x, y, z = (v / 32768.0 for v in q)
    roll = math.degrees(math.atan2(2.0 * (w * x + y * z),
                                   1.0 - 2.0 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0,
                                                 2.0 * (w * y - z * x)))))
    return roll, pitch


def parse_attk(frame):
    """解析 ATTK v1（91）/v2（95）/v3（104）帧；不匹配返回 None。

    加速度原始值为 mg，换算成 g 时除以 1000；
    角速度为 1/1024 rad/s 的整数，换算成 °/s 时乘 180/(π·1024)；
    四元数与 Kp 的定点 1.0 均为 32768，CSV 同时保留原始整数便于复核。
    """
    if len(frame) < 4:
        return None
    if frame[:4] == ATTK_MAGIC_V1:
        if len(frame) != ATTK_LEN_V1:
            return None
        (magic, tick, dt_us, valid, ax, ay, az, gx, gy, gz,
         q00, q01, q02, q03, q10, q11, q12, q13, q20, q21, q22, q23,
         kp0, kp1, kp2, skip, uart_drop, tick_max_us, seq) =             struct.unpack(ATTK_HDR_V1, frame)
        long_gaps = 0
        pwm = (0, 0, 0, 0)
        armed = 0
        version = 1
    elif frame[:4] == ATTK_MAGIC_V2:
        if len(frame) != ATTK_LEN_V2:
            return None
        (magic, tick, dt_us, valid, ax, ay, az, gx, gy, gz,
         q00, q01, q02, q03, q10, q11, q12, q13, q20, q21, q22, q23,
         kp0, kp1, kp2, skip, uart_drop, tick_max_us, seq,
         long_gaps) = struct.unpack(ATTK_HDR_V2, frame)
        pwm = (0, 0, 0, 0)
        armed = 0
        version = 2
    elif frame[:4] == ATTK_MAGIC_V3:
        if len(frame) != ATTK_LEN_V3:
            return None
        (magic, tick, dt_us, valid, ax, ay, az, gx, gy, gz,
         q00, q01, q02, q03, q10, q11, q12, q13, q20, q21, q22, q23,
         kp0, kp1, kp2, skip, uart_drop, tick_max_us, seq,
         long_gaps, p0, p1, p2, p3, armed) = struct.unpack(
             ATTK_HDR_V3, frame)
        pwm = (p0, p1, p2, p3)
        version = 3
    else:
        return None
    qs = [(q00, q01, q02, q03), (q10, q11, q12, q13),
          (q20, q21, q22, q23)]
    angles = [quat_q15_to_deg(q) for q in qs]
    # 加速度三轴为 mg，模长除以 1000 得 g（1 g = 9.80665 m/s²）
    acc_g = math.sqrt(ax * ax + ay * ay + az * az) / 1000.0
    # 角速度整数 1024 计数 = 1 rad/s，乘 180/π 得 °/s
    dps = [g * 180.0 / (math.pi * 1024.0) for g in (gx, gy, gz)]
    rec = {
        "tick": tick, "dt_us": dt_us, "valid_mask": valid,
        # valid 位低三位分别对应三组姿态，位3 表示本样本整体有效
        "sample_valid": 1 if valid & 0x08 else 0,
        "group0_valid": 1 if valid & 0x01 else 0,
        "group1_valid": 1 if valid & 0x02 else 0,
        "group2_valid": 1 if valid & 0x04 else 0,
        "acc_x_mg": ax, "acc_y_mg": ay, "acc_z_mg": az,
        "acc_g": f"{acc_g:.4f}",
        "gyro_x_q10": gx, "gyro_y_q10": gy, "gyro_z_q10": gz,
        "gyro_x_dps": f"{dps[0]:.2f}", "gyro_y_dps": f"{dps[1]:.2f}",
        "gyro_z_dps": f"{dps[2]:.2f}",
        "kp0_q15": kp0, "kp1_q15": kp1, "kp2_q15": kp2,
        "skip": skip, "uart_drop": uart_drop,
        "tick_max_us": tick_max_us, "seq": seq,
        "long_gaps": long_gaps, "frame_version": version,
        "armed": armed, "pwm0": pwm[0], "pwm1": pwm[1],
        "pwm2": pwm[2], "pwm3": pwm[3],
    }
    for i, (q, (roll, pitch)) in enumerate(zip(qs, angles)):
        rec[f"q{i}_w"], rec[f"q{i}_x"], rec[f"q{i}_y"], rec[f"q{i}_z"] = q
        rec[f"roll_{i}_deg"] = f"{roll:.3f}"
        rec[f"pitch_{i}_deg"] = f"{pitch:.3f}"
    return rec


class AttKpWorker:
    """串口/样例源读取、ATTK 解析、CSV 保存，并保留最新样本供绘图。"""

    def __init__(self, source, csv_path):
        self.source = source
        self.csv_path = Path(csv_path)
        self.rows = 0
        self.error = None
        self.latest = None
        self.frames = 0
        self.stop_event = False
        self.thread = None
        self.fp = None
        self.t0 = None

    def start(self):
        import threading
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_event = True

    def join(self, timeout=2.0):
        if self.thread:
            self.thread.join(timeout=timeout)

    def run(self):
        buf = b""
        try:
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            self.fp = open(self.csv_path, "w", newline="", encoding="utf-8-sig")
            writer = csv.DictWriter(self.fp, fieldnames=CSV_FIELDS,
                                    restval="")
            writer.writeheader()
            while not self.stop_event:
                data = self.source.read()
                if not data:
                    continue
                buf += data
                while True:
                    # 三种版本帧头可能同时存在：取缓冲区里最靠前的一个，
                    # 帧不完整时保留在 buf 等下一块数据
                    i1 = buf.find(ATTK_MAGIC_V1)
                    i2 = buf.find(ATTK_MAGIC_V2)
                    i3 = buf.find(ATTK_MAGIC_V3)
                    hits = [(i, ATTK_LEN_V1) for i in (i1,) if i >= 0]
                    hits += [(i, ATTK_LEN_V2) for i in (i2,) if i >= 0]
                    hits += [(i, ATTK_LEN_V3) for i in (i3,) if i >= 0]
                    if not hits:
                        buf = buf[-3:]
                        break
                    idx, flen = min(hits)
                    if idx:
                        buf = buf[idx:]
                    if len(buf) < flen:
                        break
                    frame, buf = buf[:flen], buf[flen:]
                    rec = parse_attk(frame)
                    if rec is None:
                        continue
                    now = time.time()
                    if self.t0 is None:
                        self.t0 = now
                    rec["recv_s"] = f"{now - self.t0:.3f}"
                    rec["recv_epoch"] = f"{now:.3f}"
                    writer.writerow(rec)
                    self.rows += 1
                    if self.rows % 20 == 0:
                        self.fp.flush()
                    self.frames += 1
                    self.latest = rec
        except Exception as exc:
            self.error = str(exc)
        finally:
            if self.fp:
                try:
                    self.fp.flush()
                    self.fp.close()
                except Exception:
                    pass
            try:
                self.source.close()
            except Exception:
                pass

    def summary_line(self):
        rec = self.latest
        if not rec:
            return "等待 ATTK…"
        groups = "".join("1" if rec[f"group{i}_valid"] else "0"
                         for i in range(3))
        return (f"ATTK {self.rows} 条 | acc={rec['acc_g']} g "
                f"valid={rec['valid_mask']:02X} 三组={groups} "
                f"skip={rec['skip']} drop={rec['uart_drop']} "
                f"长间隔={rec['long_gaps']} "
                f"tmax={rec['tick_max_us']}us")


class AttKpSampleSource:
    """样例数据：静置 → 20° 倾斜保持 → 回中 → 短平移假倾角。"""

    def __init__(self, hz=20.0):
        self.dt = 1.0 / hz
        self.t0 = time.time()
        self.n = 0
        self.seq = 0
        self.roll = [0.0, 0.0, 0.0]

    def _target(self, t):
        if t < 2.0:
            return 0.0
        if t < 4.0:
            return 20.0
        if t < 6.0:
            return 20.0
        if t < 8.0:
            return 0.0
        # 短平移：加速度扰动带来的小幅假倾角。
        return 2.0

    def _q(self, roll_deg):
        r = math.radians(roll_deg)
        cr, sr = math.cos(r / 2.0), math.sin(r / 2.0)
        # 只有 roll，pitch=0；四元数定点 1.0 对应 32768。
        return [int(round(cr * 32768.0)), int(round(sr * 32768.0)),
                0, 0]

    def read(self):
        now = time.time()
        target = int((now - self.t0) / self.dt)
        if target < self.n:
            time.sleep(self.dt / 2)
            return b""
        out = bytearray()
        while self.n <= target:
            t = self.n * self.dt
            want = self._target(t)
            # 三组一阶响应，时间常数按 Kp 增大。
            for i, rate in enumerate((2.0, 4.0, 8.0)):
                self.roll[i] += (want - self.roll[i]) * rate * self.dt
            qs = [self._q(r) for r in self.roll]
            roll_rad = math.radians(self.roll[0])
            # 加速度以 mg 为单位（1000 mg = 1 g），静止时模长约 1 g
            ax = 0
            ay = int(1000.0 * math.sin(roll_rad))
            az = int(-1000.0 * math.cos(roll_rad))
            # 角速度按 1024 计数 = 1 rad/s 生成
            gyro = int((want - self.roll[0]) * 1024.0)
            # 板端 tick 为 24 MHz 计数
            tick = int(t * 24000000.0) & 0xFFFFFFFF
            long_gaps = 1 if t >= 7.5 else 0
            dt_us = 120000 if (7.5 <= t < 7.55) else 5000
            armed = 1 if t >= 1.0 else 0
            pwm_val = 0 if t < 1.0 else (60 if t < 4.0 else
                                         (176 if t < 6.0 else 0))
            packed = struct.pack(
                ATTK_HDR_V3, ATTK_MAGIC_V3, tick, dt_us, 0x0F,
                ax, ay, az, 0, gyro, 0,
                *qs[0], *qs[1], *qs[2],
                65536, 196608, 327680,
                1 if t > 5.0 else 0, 0, 1200, self.seq, long_gaps,
                pwm_val, pwm_val, pwm_val, pwm_val, armed)
            out += packed
            self.seq += 1
            self.n += 1
        return bytes(out)

    def close(self):
        pass


class AttKpMonitor(BaseMonitor):
    def build(self):
        self._setup_plt()
        self.fig = self.plt.figure(figsize=(11, 7.0))
        ax_r = self.fig.add_subplot(2, 1, 1)
        ax_p = self.fig.add_subplot(2, 1, 2, sharex=ax_r)
        self.ax_r, self.ax_p = ax_r, ax_p
        self.lines = []
        for ax_obj, ylabel in ((ax_r, "roll (°)"), (ax_p, "pitch (°)")):
            ax_obj.grid(True, alpha=0.3)
            ax_obj.set_ylabel(ylabel)
            lines = []
            for label, _kp, color in KP_GROUPS:
                lines.append(ax_obj.plot([], [], color=color, lw=1.0,
                                         label=f"Kp={label}")[0])
            ax_obj.legend(loc="upper right", ncol=3, fontsize=8)
            self.lines.append(lines)
        ax_p.set_xlabel("时间 (s)")
        self.text = self.fig.text(0.01, 0.01, "等待 ATTK…", fontsize=9,
                                  va="bottom")
        self.fig.subplots_adjust(left=0.07, right=0.99, top=0.95, bottom=0.18)
        self._setup_window()
        self.hist_t = []
        self.hist_roll = [[], [], []]
        self.hist_pitch = [[], [], []]
        self._kp_labels = [f"Kp={g[0]}" for g in KP_GROUPS]

    def update(self, rec):
        if not rec:
            self.text.set_text("等待 ATTK…（未收到完整帧）")
            return
        # 帧里带实际 Kp；兼容旧日志时按帧值更新三条曲线的标签。
        labels = [f"Kp={rec[f'kp{i}_q15'] / 32768.0:g}"
                  for i in range(3)]
        if labels != self._kp_labels:
            self._kp_labels = labels
            for ax_obj, lines in zip((self.ax_r, self.ax_p), self.lines):
                for line, label in zip(lines, labels):
                    line.set_label(label)
                ax_obj.legend(loc="upper right", ncol=3, fontsize=8)
        t = float(rec["recv_s"])
        self.hist_t.append(t)
        sample_ok = rec["sample_valid"]
        for i in range(3):
            # 某组无效时填 NaN，曲线断开而不是画到 0，避免误读
            ok = sample_ok and rec[f"group{i}_valid"]
            self.hist_roll[i].append(float(rec[f"roll_{i}_deg"])
                                     if ok else float("nan"))
            self.hist_pitch[i].append(float(rec[f"pitch_{i}_deg"])
                                      if ok else float("nan"))
        # 滚动窗口：只保留最近 window 秒的数据
        cut = t - self.window
        while self.hist_t and self.hist_t[0] < cut:
            self.hist_t.pop(0)
            for i in range(3):
                self.hist_roll[i].pop(0)
                self.hist_pitch[i].pop(0)
        for i in range(3):
            self.lines[0][i].set_data(self.hist_t, self.hist_roll[i])
            self.lines[1][i].set_data(self.hist_t, self.hist_pitch[i])
        for ax_obj in (self.ax_r, self.ax_p):
            ax_obj.set_xlim(cut, max(cut + self.window, t))
        all_roll = [v for hs in self.hist_roll for v in hs
                    if not math.isnan(v)]
        all_pitch = [v for hs in self.hist_pitch for v in hs
                     if not math.isnan(v)]
        for ax_obj, vals in ((self.ax_r, all_roll), (self.ax_p, all_pitch)):
            lo = min(vals + [-1.0])
            hi = max(vals + [1.0])
            pad = max(1.0, (hi - lo) * 0.15)
            ax_obj.set_ylim(lo - pad, hi + pad)
        groups = "".join("1" if rec[f"group{i}_valid"] else "0"
                         for i in range(3))
        sample = "有效" if sample_ok else "无效"
        self.text.set_text(
            f"加速度模长 {rec['acc_g']} g | 样本 {sample} | "
            f"三组有效 {groups} | skip={rec['skip']} | "
            f"长间隔={rec['long_gaps']} | UART漏发={rec['uart_drop']} | "
            f"整拍最大={rec['tick_max_us']} µs | "
            f"Kp={rec['kp0_q15']}/{rec['kp1_q15']}/{rec['kp2_q15']}"
        )


def run_att_kp(args, SerialSource, pick_port):
    csv_path = Path(args.csv) if args.csv else default_csv_path()
    if args.simulate:
        source = AttKpSampleSource()
        port_name = "样例数据源"
    else:
        port_name = pick_port(args.port)
        source = SerialSource(port_name, args.baud)

    worker = AttKpWorker(source, csv_path)
    print(f"数据源：{port_name}（姿态估计 Kp 对比，ATTK 二进制 20 Hz）")
    print(f"CSV：{csv_path}")
    print("关闭窗口即停止采集、保存 CSV 并释放串口；--no-plot 只写 CSV。")
    if args.no_plot:
        run_terminal(worker, args.duration)
    else:
        worker.start()
        monitor = AttKpMonitor(worker, csv_path, args.window,
                               args.duration, "姿态估计 Kp 对比（0.5/1.0/2.0）")
        monitor.run()
    print(f"完成：{worker.rows} 条，CSV：{csv_path}")
    return 0
