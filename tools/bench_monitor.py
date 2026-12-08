#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""偏航零偏 / 饱和性能两个台架诊断的采集界面。

默认打开实时窗口并同步写 CSV；关闭窗口时停止采集、保存 CSV 并释放串口。
--no-plot 时只写 CSV 并在终端打印摘要。
"""
import csv
import datetime
import math
import time
from collections import deque
from pathlib import Path

from yaw_bench_monitor import CSV_FIELDS, parse_yaw_bench_line

ROOT = Path(__file__).resolve().parent.parent
LOG_DIR = ROOT / "data" / "logs"

YAW_STATE_NAMES = {
    0: "等待解锁（未启动）",
    1: "运行中",
    2: "完成",
    3: "未跑完（中断）",
}

STEP_NAMES = {
    0: "停桨", 1: "176", 2: "停桨", 3: "230",
    4: "停桨", 5: "176", 6: "停桨",
}


def default_csv_path(prefix):
    """默认 CSV：仓库根目录 data/logs/<prefix>_年月日_时分秒.csv。"""
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return LOG_DIR / f"{prefix}_{stamp}.csv"


def q10_to_dps(q10):
    """Q10 rad/s 转 °/s。"""
    return q10 * 180.0 / (math.pi * 1024.0)


def missing_names(mask):
    """把缺档掩码翻译成档位名称。"""
    names = []
    for bit, name in STEP_NAMES.items():
        if mask & (1 << bit):
            names.append(name)
    return "、".join(names) if names else "无"


class BenchSampleSource:
    """样例数据源，用于无硬件时验证两个窗口和 CSV。"""

    def __init__(self, kind, hz=10.0):
        self.kind = kind
        self.dt = 1.0 / hz
        self.t0 = time.time()
        self.n = 0
        self.seq = 0
        self.step_mask = 0

    def _yaw_line(self, t):
        tick = int(t * 24000000) & 0xFFFFFFFF
        seq = self.seq
        self.seq += 1
        step = 0
        run_state = 0
        stable = 0
        valid_n = 0
        raw_mean = 0
        q10_mean = 0
        missing = 0
        setpoint = 0
        if t < 1.0:
            step = 0
            run_state = 0
        elif t < 4.6:
            run_state = 1
            step = min(6, int((t - 1.0) / 0.6))
            # 故意不采 230 档，演示"缺档"。
            if step != 3:
                self.step_mask |= 1 << step
            setpoint = (0, 176, 0, 230, 0, 176, 0)[step]
            stable = 1 if ((t - 1.0) % 0.6) > 0.25 else 0
            if stable:
                valid_n = 20 + (seq % 7)
                raw_mean = -35 + (seq % 11)
                q10_mean = -2 + (seq % 5)
        else:
            run_state = 2
            step = 6
            missing = 0x7F & ~self.step_mask
            setpoint = 0
        gz = -12 + (seq % 9)
        return (f"YBS,{tick:08X},{seq},1,{step},{stable},{setpoint},"
                f"{setpoint},{setpoint},{setpoint},{setpoint},"
                f"{gz * 30},{gz},0,0,-,{valid_n},{raw_mean},{q10_mean},"
                f"{run_state},{step},7,{self.step_mask:02X},{missing:02X}")

    def _perf_line(self, t):
        tick = int(t * 24000000) & 0xFFFFFFFF
        seq = self.seq
        self.seq += 1
        if t < 1.0:
            phase = 0
            base = 0
            pwm = [0, 0, 0, 0]
            seg = 0
            srp, syaw = 32768, 32768
            amean, amax, tmean, tmax = 0, 0, 0, 0
            s1 = s2 = over5 = deadline = miss = udrop = 0
        elif t < 4.0:
            phase = 1
            base = 150
            pwm = [150, 151, 152, 153]
            seg = 0
            srp, syaw = 32768, 32768
            amean, amax, tmean, tmax = 12, 31, 4800, 5000
            s1 = s2 = over5 = deadline = miss = udrop = 0
        else:
            phase = 1
            base = 230
            seg = 1 if (seq % 20) < 12 else 2
            srp, syaw = (27533, 11832) if seg == 1 else (14970, 14970)
            pwm = [330, 331, 332, 333]
            amean, amax, tmean, tmax = 18, 40, 4900, 5120
            s1 = 40 + seq
            s2 = 8 + seq // 3
            over5 = 2 + seq // 10
            deadline = 1 + seq // 20
            miss = 0
            udrop = 1 + seq // 30
        return (f"YBA,{tick:08X},{seq},2,{phase},1,{srp},{syaw},{seg},20,"
                f"{amean},{amax},{tmean},{tmax},25,40,4900,5120,"
                f"{60 + seq // 2},18,{s1},{s2},{udrop},{miss},"
                f"{base},{pwm[0]},{pwm[1]},{pwm[2]},{pwm[3]},"
                f"{over5},{deadline}")

    def read(self):
        now = time.time()
        target = int((now - self.t0) / self.dt)
        if target < self.n:
            time.sleep(self.dt / 2)
            return b""
        lines = []
        while self.n <= target:
            t = self.n * self.dt
            if self.kind == "yaw":
                lines.append(self._yaw_line(t))
            else:
                lines.append(self._perf_line(t))
            self.n += 1
        return ("\n".join(lines) + "\n").encode("ascii")

    def close(self):
        pass


class BenchWorker:
    """串口/样例源读取、解析、写 CSV，并保存最近历史供界面绘图。"""

    def __init__(self, source, csv_path, kind):
        self.source = source
        self.csv_path = Path(csv_path)
        self.kind = kind
        self.rows = 0
        self.error = None
        self.latest = None
        self.hist = deque(maxlen=6000)
        self.stop_event = False
        self.thread = None
        self.fp = None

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
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", errors="replace").strip()
                    rec = parse_yaw_bench_line(line)
                    if rec is None:
                        continue
                    want = "YBS" if self.kind == "yaw" else "YBA"
                    if rec["kind"] != want:
                        continue
                    now = time.time()
                    rec["recv_s"] = f"{now - self.t0:.3f}" if hasattr(
                        self, "t0") else "0.000"
                    if not hasattr(self, "t0"):
                        self.t0 = now
                        rec["recv_s"] = "0.000"
                    rec["recv_epoch"] = f"{now:.3f}"
                    writer.writerow(rec)
                    self.rows += 1
                    if self.rows % 20 == 0:
                        self.fp.flush()
                    self.latest = rec
                    self.hist.append(rec)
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
            return "等待数据…"
        if self.kind == "yaw":
            state = YAW_STATE_NAMES.get(rec.get("run_state", -1), "?")
            return (f"YBS {self.rows} 条 | {state} 步骤 "
                    f"{rec.get('seq_step', '-')}/{rec.get('seq_total', '-')} "
                    f"档位 {rec.get('setpoint', '-')} "
                    f"PWM {rec.get('pwm0', '-')}/"
                    f"{rec.get('pwm1', '-')}/{rec.get('pwm2', '-')}/"
                    f"{rec.get('pwm3', '-')} "
                    f"Z={q10_to_dps(rec.get('gyro_z_q10', 0)):.1f}°/s "
                    f"缺档 {missing_names(rec.get('missing_mask', 0))}")
        return (f"YBA {self.rows} 条 | 基础 {rec.get('base_pwm', '-')} "
                f"PWM {rec.get('pwm0', '-')}/"
                f"{rec.get('pwm1', '-')}/{rec.get('pwm2', '-')}/"
                f"{rec.get('pwm3', '-')} 段 {rec.get('segment', '-')} "
                f"分配 {rec.get('alloc_mean_us', '-')}/"
                f"{rec.get('alloc_max_us', '-')}us "
                f"整拍 {rec.get('tick_mean_us', '-')}/"
                f"{rec.get('tick_max_us', '-')}us "
                f"段1 {rec.get('seg1_ticks', '-')} 段2 "
                f"{rec.get('seg2_ticks', '-')}")


class BaseMonitor:
    """TkAgg 实时窗口基类：定时刷新、关窗保存并释放串口。"""

    def __init__(self, worker, csv_path, window=10.0, duration=0, title=""):
        self.worker = worker
        self.csv_path = csv_path
        self.window = window
        self.duration = duration
        self.title = title
        self.fig = None
        self.plt = None
        self.timer = None
        self.start_time = time.time()
        self.closed = False

    def _setup_plt(self):
        import matplotlib
        matplotlib.use("TkAgg")
        import matplotlib.pyplot as plt

        self.plt = plt
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei",
                                           "Noto Sans CJK SC", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False

    def _setup_window(self):
        self.fig.canvas.manager.set_window_title(self.title)
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self.timer = self.fig.canvas.new_timer(interval=100)
        self.timer.add_callback(self._on_timer)
        self.timer.start()

    def build(self):
        raise NotImplementedError

    def _on_close(self, _event=None):
        if self.closed:
            return
        self.closed = True
        try:
            self.timer.stop()
        except Exception:
            pass
        self.worker.stop()
        self.worker.join()
        try:
            self.plt.close(self.fig)
        except Exception:
            pass

    def _on_timer(self):
        if self.closed:
            return
        if self.duration and time.time() - self.start_time >= self.duration:
            self._on_close()
            return
        rec = self.worker.latest
        self.update(rec)
        self.fig.canvas.draw_idle()

    def update(self, rec):
        raise NotImplementedError

    def show(self):
        try:
            self.plt.show()
        finally:
            if not self.closed:
                self._on_close()

    def run(self):
        self.build()
        self.show()


class YawBiasMonitor(BaseMonitor):
    def build(self):
        self._setup_plt()
        self.fig = self.plt.figure(figsize=(11, 7.2))
        ax_g = self.fig.add_subplot(2, 1, 1)
        ax_p = self.fig.add_subplot(2, 1, 2, sharex=ax_g)
        self.ax_g, self.ax_p = ax_g, ax_p
        ax_g.grid(True, alpha=0.3)
        ax_g.set_ylabel("Z 轴角速度 (°/s)")
        self.line_g, = ax_g.plot([], [], color="#1f77b4", lw=1.2, label="Z 轴")
        ax_g.legend(loc="upper right", fontsize=8)
        ax_p.grid(True, alpha=0.3)
        ax_p.set_ylabel("PWM")
        ax_p.set_ylim(0, 300)
        ax_p.set_xlabel("时间 (s)")
        self.line_set, = ax_p.plot([], [], color="#000000", lw=1.0,
                                   ls="--", label="档位")
        self.lines_p = [
            ax_p.plot([], [], lw=1.0, label=name)[0]
            for name in ("前", "后", "左", "右")
        ]
        ax_p.legend(loc="upper right", ncol=5, fontsize=8)
        self.text = self.fig.text(0.01, 0.01, "等待数据…", fontsize=9,
                                  va="bottom")
        self.fig.subplots_adjust(left=0.07, right=0.99, top=0.95, bottom=0.20)
        self._setup_window()
        self.hist_t = []
        self.hist_g = []
        self.hist_p = [[] for _ in range(4)]
        self.hist_s = []

    def update(self, rec):
        if not rec:
            self.text.set_text("等待数据…（未收到 YBS 帧）")
            return
        t = float(rec["recv_s"])
        self.hist_t.append(t)
        self.hist_g.append(q10_to_dps(rec.get("gyro_z_q10", 0)))
        for i in range(4):
            self.hist_p[i].append(rec.get(f"pwm{i}", 0))
        self.hist_s.append(rec.get("setpoint", 0))
        cut = t - self.window
        while self.hist_t and self.hist_t[0] < cut:
            self.hist_t.pop(0)
            self.hist_g.pop(0)
            self.hist_s.pop(0)
            for hist in self.hist_p:
                hist.pop(0)
        self.line_g.set_data(self.hist_t, self.hist_g)
        self.line_set.set_data(self.hist_t, self.hist_s)
        for line, hist in zip(self.lines_p, self.hist_p):
            line.set_data(self.hist_t, hist)
        self.ax_g.set_xlim(cut, max(cut + self.window, t))
        gmax = max([abs(v) for v in self.hist_g] + [1.0])
        self.ax_g.set_ylim(-gmax * 1.2, gmax * 1.2)
        state = YAW_STATE_NAMES.get(rec.get("run_state", -1), "?")
        missing = rec.get("missing_mask", 0) or 0
        state_text = state
        if rec.get("run_state") == 1:
            state_text = (f"运行中 步骤 {rec.get('seq_step', '-')}"
                          f"/{rec.get('seq_total', '-')}")
        if missing:
            state_text += f"；缺档：{missing_names(missing)}"
        elif rec.get("run_state") == 0:
            state_text += "；请低杆解锁启动"
        self.text.set_text(
            f"{state_text}\n"
            f"档位 {rec.get('setpoint', '-')}  "
            f"PWM {rec.get('pwm0', '-')}/{rec.get('pwm1', '-')}/"
            f"{rec.get('pwm2', '-')}/{rec.get('pwm3', '-')}  "
            f"稳定采样 {'是' if rec.get('stable') else '否'}\n"
            f"Z 轴 {q10_to_dps(rec.get('gyro_z_q10', 0)):+.2f} °/s  "
            f"窗口样本 {rec.get('valid_n', '-')}  "
            f"原始均值 {rec.get('gyro_z_raw_mean', '-')} LSB  "
            f"扣偏均值 {rec.get('gyro_z_q10_mean', '-')} Q10"
        )


class AllocPerfMonitor(BaseMonitor):
    def build(self):
        self._setup_plt()
        self.fig = self.plt.figure(figsize=(11, 8.2))
        ax_t = self.fig.add_subplot(3, 1, 1)
        ax_p = self.fig.add_subplot(3, 1, 2, sharex=ax_t)
        ax_s = self.fig.add_subplot(3, 1, 3)
        self.ax_t, self.ax_p, self.ax_s = ax_t, ax_p, ax_s
        ax_t.grid(True, alpha=0.3)
        ax_t.set_ylabel("耗时 (µs)")
        self.line_alloc, = ax_t.plot([], [], color="#1f77b4", lw=1.0,
                                     label="分配器")
        self.line_tick, = ax_t.plot([], [], color="#d62728", lw=1.0,
                                    label="整拍")
        ax_t.axhline(5000, color="#d62728", ls="--", lw=1.0, label="5 ms")
        ax_t.legend(loc="upper right", ncol=3, fontsize=8)
        ax_p.grid(True, alpha=0.3)
        ax_p.set_ylabel("PWM")
        ax_p.set_ylim(0, 400)
        self.line_base, = ax_p.plot([], [], color="#000000", lw=1.0,
                                    ls="--", label="基础")
        self.lines_p = [
            ax_p.plot([], [], lw=1.0, label=name)[0]
            for name in ("前", "后", "左", "右")
        ]
        ax_p.legend(loc="upper right", ncol=5, fontsize=8)
        ax_s.grid(True, alpha=0.3)
        ax_s.set_ylabel("累计拍数")
        self.bars = ax_s.bar(["第一段", "第二段"], [0, 0],
                             color=["#1f77b4", "#ff7f0e"])
        ax_s.set_ylim(0, 10)
        self.text = self.fig.text(0.01, 0.01, "等待数据…", fontsize=9,
                                  va="bottom")
        self.fig.subplots_adjust(left=0.07, right=0.99, top=0.95, bottom=0.18)
        self._setup_window()
        self.hist_t = []
        self.hist_alloc = []
        self.hist_tick = []
        self.hist_base = []
        self.hist_p = [[] for _ in range(4)]

    def update(self, rec):
        if not rec:
            self.text.set_text("等待数据…（未收到 YBA 帧）")
            return
        t = float(rec["recv_s"])
        self.hist_t.append(t)
        self.hist_alloc.append(rec.get("alloc_mean_us", 0))
        self.hist_tick.append(rec.get("tick_mean_us", 0))
        self.hist_base.append(rec.get("base_pwm", 0))
        for i in range(4):
            self.hist_p[i].append(rec.get(f"pwm{i}", 0))
        cut = t - self.window
        while self.hist_t and self.hist_t[0] < cut:
            self.hist_t.pop(0)
            self.hist_alloc.pop(0)
            self.hist_tick.pop(0)
            self.hist_base.pop(0)
            for hist in self.hist_p:
                hist.pop(0)
        self.line_alloc.set_data(self.hist_t, self.hist_alloc)
        self.line_tick.set_data(self.hist_t, self.hist_tick)
        self.line_base.set_data(self.hist_t, self.hist_base)
        for line, hist in zip(self.lines_p, self.hist_p):
            line.set_data(self.hist_t, hist)
        self.ax_t.set_xlim(cut, max(cut + self.window, t))
        tmax = max(self.hist_tick + [5000]) * 1.15
        self.ax_t.set_ylim(0, tmax)
        s1 = rec.get("seg1_ticks", 0)
        s2 = rec.get("seg2_ticks", 0)
        self.bars[0].set_height(s1)
        self.bars[1].set_height(s2)
        self.ax_s.set_ylim(0, max(10, s1, s2) * 1.2)
        srp = rec.get("s_rp_q15", 0) / 32768.0
        syaw = rec.get("s_yaw_q15", 0) / 32768.0
        self.text.set_text(
            f"基础 PWM {rec.get('base_pwm', '-')}  "
            f"实际 {rec.get('pwm0', '-')}/{rec.get('pwm1', '-')}/"
            f"{rec.get('pwm2', '-')}/{rec.get('pwm3', '-')}  "
            f"段 {rec.get('segment', '-')}  "
            f"s_rp={srp:.2f} s_yaw={syaw:.2f}\n"
            f"分配器 {rec.get('alloc_mean_us', '-')}/"
            f"{rec.get('alloc_max_us', '-')} µs  "
            f"整拍 {rec.get('tick_mean_us', '-')}/"
            f"{rec.get('tick_max_us', '-')} µs（5 ms 参考线）\n"
            f"段1 {s1} 拍  段2 {s2} 拍  "
            f">5ms {rec.get('over5ms_ticks', '-')}  "
            f"错过截止 {rec.get('deadline_miss_ticks', '-')}  "
            f"调度跳过 {rec.get('missed_ticks', '-')}  "
            f"UART漏帧 {rec.get('uart_drop', '-')}"
        )


def run_terminal(worker, duration):
    """--no-plot：只采集、写 CSV，终端打印摘要。"""
    worker.start()
    start = time.time()
    last = 0.0
    try:
        while worker.thread and worker.thread.is_alive():
            time.sleep(0.2)
            now = time.time()
            if now - last >= 1.0:
                last = now
                print(worker.summary_line(), flush=True)
            if duration and now - start >= duration:
                break
            if worker.error:
                print(f"串口错误：{worker.error}")
                break
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        worker.stop()
        worker.join()


def _run(args, SerialSource, pick_port, kind):
    if kind == "yaw":
        csv_path = Path(args.csv) if args.csv else default_csv_path("yaw_bias")
        title = "偏航零偏测量（YBS）"
        window = max(args.window, 30.0)
    else:
        csv_path = Path(args.csv) if args.csv else default_csv_path(
            "allocator_perf")
        title = "饱和性能测量（YBA）"
        window = args.window

    if args.simulate:
        source = BenchSampleSource(kind)
        port_name = "样例数据源"
    else:
        port_name = pick_port(args.port)
        source = SerialSource(port_name, args.baud)

    worker = BenchWorker(source, csv_path, kind)
    print(f"数据源：{port_name}（{title}）")
    print(f"CSV：{csv_path}")
    if kind == "yaw":
        print("保持机身固定、油门低位、姿态杆回中，然后低杆解锁启动一次自动档位。")
    else:
        print("低杆解锁后直接走正式控制链，用遥控杆触发饱和。")
    print("关闭窗口即停止采集并保存 CSV；--no-plot 只写 CSV。")

    if args.no_plot:
        run_terminal(worker, args.duration)
    else:
        worker.start()
        if kind == "yaw":
            monitor = YawBiasMonitor(worker, csv_path, window,
                                     args.duration, title)
        else:
            monitor = AllocPerfMonitor(worker, csv_path, window,
                                       args.duration, title)
        monitor.run()
    print(f"完成：{worker.rows} 条，CSV：{csv_path}")
    return 0


def run_yaw_bias(args, SerialSource, pick_port):
    return _run(args, SerialSource, pick_port, "yaw")


def run_alloc_perf(args, SerialSource, pick_port):
    return _run(args, SerialSource, pick_port, "perf")
