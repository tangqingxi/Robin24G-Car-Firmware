#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""高度/气压联合采集：B6、BR/BE/BC/BF、BH/BI、BP/BS/BT 与旧 BC1。

窗口关闭时保存完整 CSV；不预设动作时间。B6 已是向上为正，只做单位换算。
"""
import csv
import datetime
import os
import queue
import statistics
import threading
import time

from baro_rate_monitor import (parse_control_line, parse_error_line,
                               parse_est_line, parse_k3_line,
                               parse_phase_line, parse_rate_line)

HEIGHT_CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "kind", "tick", "seq",
    "raw_pressure", "temp_raw", "temp_tick", "comp_01pa",
    "fixed_h_mm", "rt_h_mm",
    "qw", "qx", "qy", "qz", "ax", "ay", "az", "az_pred_q16",
    "h_mm", "vz_mm_s",
    "hb_tick", "hb_mm", "h_fused_mm", "h_out_mm", "v_baro_mm_s",
    "b_online_q16", "residual_mm", "dt_baro_ms", "ab_flags",
    "pwm0", "pwm1", "pwm2", "pwm3",
    "az_raw_q16", "az_used_q16", "motor_flags",
    "az_live_q16", "az_ref_q16", "acc_ax_mg", "acc_ay_mg", "acc_az_mg",
    "roll_cdeg", "pitch_cdeg", "ref_n", "az_src_flags",
    "z_raw_mean", "z_pre_mean", "z_post_mean",
    "z_raw_min", "z_raw_max", "z_n", "z_flags",
    "p_01pa", "pressure_tick", "dt_ms", "est_flags",
    "k3_mode", "k3_exit", "k3_reject", "k3_flags",
    "k3_target_mm", "k3_h_mm", "k3_vz_mm_s", "k3_trim",
    "k3_base_thr", "k3_req_thr",
    "k3_target_vz_up_mm_s", "k3_base_pwm", "k3_limit_flags",
    "k3_hover_pwm", "k3_offset",
    "rate_cfg_hz", "rate_elapsed_ms", "rate_samples", "rate_hb",
    "rate_x100", "rate_median_ms", "rate_max_ms", "rate_dups",
    "prs_cfg", "tmp_cfg", "meas_cfg",
    "notready", "readfail", "defer", "retry", "retry_exhaust",
    "temp_updates", "remain_min_us", "late_max_us",
    "ready_us", "press_us", "comp_us",
    "valid", "zero_n", "zero_ready", "imu_ready", "bias_ready", "cal_valid",
    "imu_max_us", "baro_max_us", "fusion_max_us", "uart_max_us", "full_max_us",
    "over5ms", "missed", "tx_drop", "az_n", "hb_n", "gap",
    "pm_ctrl_tick", "pm_age_us", "pm_drop", "pm_armed",
]

GAP_S = 0.35
# D7 使用压力样本序号，重复值表示样本没有更新。
_D7_PAIRS = ("notready retry_exhaust status_fail pressure_fail temp_fail temp_updates "
             "defer pressure_reads temp_expired pressure_late comp_fail retry_ok "
             "temp_age_ms pressure_age_ms").split()
_D7_BITS = "armed altitude vert_valid hold_available alt_valid target_valid alloc_valid pwm_on".split()
for field in _D7_PAIRS + _D7_BITS + ["ready_reg", "phase", "step", "readfail", "retry_now"]:
    if field not in HEIGHT_CSV_FIELDS:
        HEIGHT_CSV_FIELDS.append(field)

# D8 每帧为同一控制拍的时间戳，24 个计数为 1 微秒。各字段为相邻采样点的时间差。
_D8_STAGES = ("rc_imu_us attitude_est_us vertical_safe_us manual_us altitude_us "
              "thrust_us att_ctrl_us rate_ctrl_us allocator_us pwm_us baro_us telemetry_us").split()
HEIGHT_CSV_FIELDS.extend(_D8_STAGES + [
    "pre_i2c_us", "imu_i2c_us", "imu_post_us",
    "loop_us", "entry_late_us", "baro_budget_us", "ctrl_hz", "missed_delta",
])


def parse_d8(line):
    """按无符号差值解码计时点，保留负余量以区分超时与余量不足。"""
    if len(line) != 123 or any(c not in "0123456789abcdefABCDEF" for c in line[3:]):
        return None
    w = [int(line[i:i+8], 16) for i in range(3, 123, 8)]
    late = w[14] >> 16
    rec = dict(kind=line[:2], tick=w[0], seq=w[13] >> 16, missed=w[13] & 65535,
               entry_late_us=late, step=(w[14] >> 8) & 255)
    rec.update({k: (w[14] >> i) & 1 for i, k in enumerate(_D7_BITS)})
    if line.startswith("D9,"):
        # 前四段为相对计数，每秒 24000000 计数，恢复原始时间戳后复用统计。
        a, b, c, d = w[1] >> 16, w[1] & 65535, w[2] >> 16, w[2] & 65535
        rec.update(pre_i2c_us=round(a/24, 3), imu_i2c_us=round(b/24, 3),
                   imu_post_us=round(c/24, 3))
        w[1] = (w[0] + a + b + c) & 0xffffffff
        w[2] = (w[1] + d) & 0xffffffff
    for i, field in enumerate(_D8_STAGES):
        rec[field] = round(((w[i+1] - w[i]) & 0xffffffff) / 24, 3)
    rec["loop_us"] = round(((w[12] - w[0]) & 0xffffffff) / 24, 3)
    # 迟到满一拍时主循环重排下一拍，按新的截止时间计算。
    budget = 5000 - (late if late < 5000 else 0)
    rec["baro_budget_us"] = round(budget - ((w[10] - w[0]) & 0xffffffff) / 24, 3)
    return rec


CSV_KEYS = [k for k in HEIGHT_CSV_FIELDS
            if k not in ("recv_s", "recv_epoch", "rel_s", "kind", "tick",
                         "seq", "gap")]


def _opt_int(text, base=10):
    return None if text == "" else int(text, base)


def parse_baro_pressure_line(line):
    p = line.strip().split(",")
    if len(p) != 10 or p[0] != "BP":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        raw = int(p[3])
        temp = _opt_int(p[4])
        temp_tick = _opt_int(p[5], 16)
        comp = _opt_int(p[6])
        fixed = _opt_int(p[7])
        rt = _opt_int(p[8])
        valid = int(p[9])
    except ValueError:
        return None
    if (not (0 <= tick <= 0xFFFFFFFF) or seq < 0
            or not (0 <= valid <= 255)
            or ((fixed is None or rt is None) and valid != 0)):
        return None
    return {"kind": "BP", "tick": tick, "seq": seq, "raw_pressure": raw,
            "temp_raw": temp, "temp_tick": temp_tick, "comp_01pa": comp,
            "fixed_h_mm": fixed, "rt_h_mm": rt, "valid": valid}


def parse_baro_att_line(line):
    p = line.strip().split(",")
    if len(p) != 11 or p[0] != "BA":
        return None
    try:
        tick = int(p[1])
        seq = int(p[2])
        vals = [int(v) for v in p[3:11]]
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    return {"kind": "BA", "tick": tick, "seq": seq,
            "qw": vals[0], "qx": vals[1], "qy": vals[2], "qz": vals[3],
            "ax": vals[4], "ay": vals[5], "az": vals[6],
            "valid": vals[7]}


def parse_baro_vz_line(line):
    p = line.strip().split(",")
    if len(p) != 7 or p[0] != "BV":
        return None
    try:
        tick = int(p[1])
        seq = int(p[2])
        az_pred = int(p[3])
        h = int(p[4])
        vz = int(p[5])
        valid = int(p[6])
    except ValueError:
        return None
    return {"kind": "BV", "tick": tick, "seq": seq, "az_pred_q16": az_pred,
            "h_mm": h, "vz_mm_s": vz, "valid": valid}


def parse_baro_bh_line(line):
    p = line.strip().split(",")
    if len(p) != 8 or p[0] != "BH":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = [int(v) for v in p[3:8]]
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    hb, hf, ho, vz, flags = vals
    return {"kind": "BH", "tick": tick, "seq": seq, "hb_mm": hb,
            "h_fused_mm": hf, "h_out_mm": ho, "vz_mm_s": vz,
            "valid": flags}


def parse_baro_bi_line(line):
    p = line.strip().split(",")
    if len(p) != 9 or p[0] != "BI":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        hb_tick = int(p[3], 16)
        vbaro = int(p[4])
        b = int(p[5])
        residual = int(p[6])
        dt = int(p[7])
        flags = int(p[8])
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    return {"kind": "BI", "tick": tick, "seq": seq, "hb_tick": hb_tick,
            "v_baro_mm_s": vbaro, "b_online_q16": b,
            "residual_mm": residual, "dt_baro_ms": dt, "valid": flags}


def parse_baro_motor_line(line):
    p = line.strip().split(",")
    if len(p) != 11 or p[0] != "BM":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = [int(v) for v in p[3:11]]
    except ValueError:
        return None
    pwm, raw, used, n, flags = vals[:4], vals[4], vals[5], vals[6], vals[7]
    return {"kind": "BM", "tick": tick, "seq": seq,
            "pwm0": pwm[0], "pwm1": pwm[1], "pwm2": pwm[2], "pwm3": pwm[3],
            "az_raw_q16": raw, "az_used_q16": used, "az_n": n,
            "motor_flags": flags, "valid": flags}


def parse_baro_pm_line(line):
    """PM 压力测量帧，兼容旧 15 字段和新 17 字段。

    旧：
      PM,tick,seq,p_01pa,ctrl_tick,pwm0..3,hb,h,vz,age_us,drop,flags
    新：在 flags 后追加 raw_temp,temp_tick。
    p_01pa 为芯片温补压力（0.1 Pa）；raw_temp 为 LPC2623 原始温度计数，
    temp_tick 为其板端 tick。flags bit5 表示温度 tick 有效。
    """
    p = line.strip().split(",")
    if p[0] != "PM" or len(p) not in (15, 17):
        return None
    try:
        sample_tick = int(p[1], 16)
        seq = int(p[2])
        pressure = int(p[3])
        ctrl_tick = int(p[4], 16)
        pwm = [int(v) for v in p[5:9]]
        hb, h, vz = (int(v) for v in p[9:12])
        age_us = int(p[12])
        drop = int(p[13])
        flags = int(p[14])
        raw_temp = int(p[15]) if len(p) == 17 else None
        temp_tick = int(p[16], 16) if len(p) == 17 else None
    except ValueError:
        return None
    if not (0 <= sample_tick <= 0xFFFFFFFF
            and 0 <= ctrl_tick <= 0xFFFFFFFF):
        return None
    if seq < 0 or not (0 <= age_us <= 0xFFFFFFFF):
        return None
    if not (0 <= drop <= 0xFFFFFFFF) or not (0 <= flags <= 0xFF):
        return None
    if any(v < 0 or v > 0xFFFF for v in pwm):
        return None
    if temp_tick is not None and not (0 <= temp_tick <= 0xFFFFFFFF):
        return None
    # p_01pa 沿用 B6 的 0.1 Pa 计数；界面换算成 Pa 时除以 10。
    return {"kind": "PM", "tick": sample_tick, "seq": seq,
            "pressure_tick": sample_tick, "p_01pa": pressure,
            "pm_ctrl_tick": ctrl_tick,
            "pwm0": pwm[0], "pwm1": pwm[1], "pwm2": pwm[2], "pwm3": pwm[3],
            "hb_mm": hb, "h_mm": h, "vz_mm_s": vz,
            "pm_age_us": age_us, "pm_drop": drop,
            "est_flags": flags & 0x0F, "pm_armed": 1 if flags & 0x10 else 0,
            "pm_temp_valid": 1 if flags & 0x20 else 0,
            "temp_raw": raw_temp, "temp_tick": temp_tick,
            "valid": flags & 0x0F}


def parse_baro_mk_line(line):
    """电机诊断 K3 短按时间标记。"""
    p = line.strip().split(",")
    if len(p) != 3 or p[0] != "MK":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    return {"kind": "MK", "tick": tick, "seq": seq}


def parse_baro_azsrc_line(line):
    p = line.strip().split(",")
    if len(p) != 13 or p[0] != "BZ":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = [int(v) for v in p[3:13]]
    except ValueError:
        return None
    return {"kind": "BZ", "tick": tick, "seq": seq,
            "az_live_q16": vals[0], "az_ref_q16": vals[1],
            "acc_ax_mg": vals[2], "acc_ay_mg": vals[3], "acc_az_mg": vals[4],
            "roll_cdeg": vals[5], "pitch_cdeg": vals[6],
            "az_n": vals[7], "ref_n": vals[8], "az_src_flags": vals[9],
            "valid": vals[9]}


def parse_baro_z_line(line):
    p = line.strip().split(",")
    if len(p) != 14 or p[0] != "B3":
        return None
    try:
        tick = int(p[1], 16)
        seq = int(p[2])
        vals = [int(v) for v in p[3:14]]
    except ValueError:
        return None
    pwm = vals[:4]
    return {"kind": "B3", "tick": tick, "seq": seq,
            "pwm0": pwm[0], "pwm1": pwm[1], "pwm2": pwm[2], "pwm3": pwm[3],
            "z_raw_mean": vals[4], "z_pre_mean": vals[5],
            "z_post_mean": vals[6], "z_raw_min": vals[7],
            "z_raw_max": vals[8], "z_n": vals[9], "z_flags": vals[10],
            "valid": vals[10]}


def parse_baro_status_line(line):
    p = line.strip().split(",")
    if len(p) != 13 or p[0] != "BS":
        return None
    try:
        vals = [int(v) for v in p[1:13]]
    except ValueError:
        return None
    return {"kind": "BS", "tick": vals[0], "seq": vals[1],
            "zero_n": vals[2], "zero_ready": vals[3], "imu_ready": vals[4],
            "bias_ready": vals[5], "cal_valid": vals[6], "az_n": vals[7],
            "hb_n": vals[8], "over5ms": vals[9], "missed": vals[10],
            "tx_drop": vals[11]}


def parse_baro_timing_line(line):
    p = line.strip().split(",")
    if len(p) != 8 or p[0] != "BT":
        return None
    try:
        vals = [int(v) for v in p[1:8]]
    except ValueError:
        return None
    return {"kind": "BT", "tick": vals[0], "seq": vals[1],
            "imu_max_us": vals[2], "baro_max_us": vals[3],
            "fusion_max_us": vals[4], "uart_max_us": vals[5],
            "full_max_us": vals[6]}


def parse_baro_comp_line(line):
    p = line.strip().split(",")
    if len(p) != 8 or p[0] != "BC1":
        return None
    try:
        tick = int(p[1])
        seq = int(p[2])
        raw = int(p[3])
        temp = _opt_int(p[4])
        temp_tick = _opt_int(p[5])
        comp = _opt_int(p[6])
        valid = int(p[7])
    except ValueError:
        return None
    if (not (0 <= tick <= 0xFFFFFFFF) or seq < 0
            or valid not in (0, 1)
            or (valid and comp is None) or (not valid and comp is not None)
            or (temp is not None and temp_tick is None)):
        return None
    return {"tick": tick, "seq": seq,
            "raw_pressure": raw, "temp_raw": temp, "temp_tick": temp_tick,
            "comp_01pa": comp, "valid": valid}


def parse_line(line):
    if line.startswith(("D8,", "D9,")):
        return parse_d8(line)
    if line.startswith("D7,"):
        if len(line) != 91 or any(c not in "0123456789abcdefABCDEF" for c in line[3:]):
            return None
        w = [int(line[i:i+8], 16) for i in range(3, 91, 8)]
        rec = dict(kind="D7", tick=w[0], seq=w[1], ready_reg=hex(w[9] >> 24),
                   phase=(w[9] >> 16) & 255, step=(w[9] >> 8) & 255,
                   readfail=w[10] >> 16, retry_now=w[10] & 65535)
        rec.update(zip(_D7_PAIRS, [n for x in w[2:9] for n in (x >> 16, x & 65535)]))
        rec.update({k: (w[9] >> i) & 1 for i, k in enumerate(_D7_BITS)})
        return rec
    if line.startswith("BC1,"):
        rec = parse_baro_comp_line(line)
        if rec:
            rec["kind"] = "BC1"
        return rec
    if line.startswith("BP,"):
        return parse_baro_pressure_line(line)
    if line.startswith("BA,"):
        return parse_baro_att_line(line)
    if line.startswith("BV,"):
        return parse_baro_vz_line(line)
    if line.startswith("BH,"):
        return parse_baro_bh_line(line)
    if line.startswith("BI,"):
        return parse_baro_bi_line(line)
    if line.startswith("BM,"):
        return parse_baro_motor_line(line)
    if line.startswith("PM,"):
        return parse_baro_pm_line(line)
    if line.startswith("MK,"):
        return parse_baro_mk_line(line)
    if line.startswith("BZ,"):
        return parse_baro_azsrc_line(line)
    if line.startswith("B3,"):
        return parse_baro_z_line(line)
    if line.startswith("B6,"):
        return parse_est_line(line)
    if line.startswith("K6,"):
        return parse_k3_line(line)
    if line.startswith("BR,"):
        return parse_rate_line(line)
    if line.startswith("BE,"):
        return parse_error_line(line)
    if line.startswith("BC,"):
        return parse_control_line(line)
    if line.startswith("BF,"):
        return parse_phase_line(line)
    if line.startswith("BS,"):
        return parse_baro_status_line(line)
    if line.startswith("BT,"):
        return parse_baro_timing_line(line)
    return None


class HeightEstWorker(threading.Thread):
    """高度/气压联合采集线程；一条串口写一张宽表 CSV。"""

    def __init__(self, source, csv_path, sample_queue, duration=0, clock=None):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = csv_path
        self.queue = sample_queue
        self.duration = duration
        if clock is None:
            from vf_monitor import TickClock
            clock = TickClock()
        self.clock = clock
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.seq_gaps = 0
        self.seq_lost = 0
        self.counts = {}
        self.last_seq = {}
        self.last_rel = {}
        self.last_ab = None
        self.last_bi = None
        self.last_b6 = None
        self.last_br = None
        self.last_be = None
        self.last_bc = None
        self.last_bf = None
        self.last_mk = None
        self.last_k6 = None
        self.last_d8 = None
        self.error = ""
        self.start_wall = time.time()
        self._buf = b""

    def stop(self):
        self.stop_event.set()

    def _accept(self, rec, writer):
        now = time.time()
        kind = rec["kind"]
        rec["recv_s"] = round(now - self.start_wall, 6)
        rec["recv_epoch"] = round(now, 3)
        rec["rel_s"] = round(self.clock.add(rec["tick"]), 6)
        # 两种诊断帧的序号分别来自气压采样和实际执行的控制拍，不是串口帧号。
        if kind in ("D8", "D9"):
            old = self.last_d8
            if old is not None:
                ticks = (rec["tick"] - old["tick"]) & 0xffffffff
                if 0 < ticks < 24000000 * 5:
                    rec["ctrl_hz"] = round(((rec["seq"] - old["seq"]) & 65535) * 24000000 / ticks, 2)
                    rec["missed_delta"] = (rec["missed"] - old["missed"]) & 65535
            self.last_d8 = rec
        prev_seq = None if kind in ("D7", "D8", "D9") else self.last_seq.get(kind)
        prev_rel = self.last_rel.get(kind)
        if prev_seq is not None and rec["seq"] != prev_seq + 1:
            self.seq_gaps += 1
            if rec["seq"] > prev_seq + 1:
                self.seq_lost += rec["seq"] - prev_seq - 1
        rec["gap"] = 1 if prev_seq is not None and (
            rec["seq"] != prev_seq + 1
            or rec["rel_s"] - prev_rel > GAP_S) else 0
        self.last_seq[kind] = rec["seq"]
        self.last_rel[kind] = rec["rel_s"]
        if kind == "BH":
            rec["ab_flags"] = rec["valid"]
            self.last_ab = rec
        elif kind == "BI":
            rec["ab_flags"] = rec["valid"]
            self.last_bi = rec
        elif kind == "B6":
            self.last_b6 = rec
        elif kind == "BR":
            self.last_br = rec
        elif kind == "BE":
            self.last_be = rec
        elif kind == "BC":
            self.last_bc = rec
        elif kind == "BF":
            self.last_bf = rec
        elif kind == "MK":
            self.last_mk = rec
        elif kind == "K6":
            self.last_k6 = rec
        row = {k: "" for k in HEIGHT_CSV_FIELDS}
        row.update({"recv_s": rec["recv_s"], "recv_epoch": rec["recv_epoch"],
                    "rel_s": rec["rel_s"], "kind": kind,
                    "tick": rec["tick"], "seq": rec["seq"],
                    "gap": rec["gap"]})
        for key in CSV_KEYS:
            if key in rec and rec[key] is not None:
                row[key] = rec[key]
        writer.writerow(row)
        self.records += 1
        self.counts[kind] = self.counts.get(kind, 0) + 1

    def run(self):
        tmp = self.csv_path + ".tmp"
        try:
            with open(tmp, "w", newline="", encoding="utf-8-sig") as fp:
                writer = csv.DictWriter(fp, fieldnames=HEIGHT_CSV_FIELDS)
                writer.writeheader()
                while not self.stop_event.is_set():
                    chunk = self.source.read()
                    if not chunk:
                        if self.duration and time.time() - self.start_wall >= self.duration:
                            break
                        time.sleep(0.01)
                        continue
                    self._buf += chunk
                    while b"\n" in self._buf:
                        raw, self._buf = self._buf.split(b"\n", 1)
                        line = raw.decode("ascii", errors="ignore").strip()
                        if not line:
                            continue
                        rec = parse_line(line)
                        if rec is None:
                            # 姿态帧与 B6/K6 共用串口，气压模式只保存气压日志。
                            if not line.startswith("ATT t="):
                                self.bad += 1
                            continue
                        self._accept(rec, writer)
                        if rec["kind"] in ("D7", "D8", "D9"):
                            continue  # 诊断数据只写入同一张表，不影响实时曲线。
                        try:
                            self.queue.put_nowait(rec)
                        except queue.Full:
                            pass
            os.replace(tmp, self.csv_path)
        except Exception as exc:
            self.error = str(exc)
            try:
                if os.path.exists(tmp):
                    os.replace(tmp, self.csv_path)
            except OSError:
                pass
        finally:
            # 关窗或异常退出都必须释放串口。
            try:
                self.source.close()
            except Exception:
                pass


class HeightEstPlot:
    """B6 纯气压、BH/BI α–β、旧 BP/BV 和 BC1 的联合曲线。"""

    PLOT_MS = 200

    def __init__(self, worker, csv_path, window=10.0, duration=0):
        self.worker = worker
        self.csv_path = csv_path
        self.window = max(float(window or 10.0), 2.0)
        self.duration = duration
        self.records = []
        self._baseline_state = "collecting"
        self._baseline_source = None
        self._pm_seen = False
        self._baseline_candidates = []
        self._p0_01pa = None
        self.mode = None
        self.fig = None
        self.timer = None
        self._closed = False

    def build(self):
        import matplotlib
        if not os.environ.get("BARO_COMP_HEADLESS"):
            matplotlib.use("TkAgg")
        import matplotlib.pyplot as plt
        self.plt = plt
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei",
                                           "Noto Sans CJK SC", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        self.fig, (self.ax_est, self.ax_top, self.ax_bottom) = plt.subplots(
            3, 1, sharex=True, figsize=(12.8, 9.6))
        self.fig.canvas.manager.set_window_title(
            "Robin_24G_Car 高度/气压监视器")
        # 三张图共用板端时间轴：估计高度在上，HB 居中，垂速在下。
        self.l_est_height = self.ax_est.plot(
            [], [], color="#2ca02c", lw=1.1)[0]
        # 当前测量模式：上图四路实际 PWM 和均值。
        self.l_pwm4 = [
            self.ax_est.plot([], [], color=color, lw=0.9)[0]
            for color in ("#17becf", "#bcbd22", "#e377c2", "#7f7f7f")
        ]
        self.ax_est.set_ylim(0, 420)
        self.ax_est.legend(self.l_pwm4 + [self.l_est_height],
                           ["PWM0", "PWM1", "PWM2", "PWM3", "均值"],
                           loc="upper left", fontsize=7, framealpha=0.6)
        # 电机诊断 PM 帧的四路实际 PWM 画在估计高度图的右轴。
        self.ax_pwm = self.ax_est.twinx()
        self.l_pwm = [
            self.ax_pwm.plot([], [], color=color, lw=0.9)[0]
            for color in ("#17becf", "#bcbd22", "#e377c2", "#7f7f7f")
        ]
        self.ax_pwm.set_visible(False)
        self.ax_pwm.set_ylabel("四路实际 PWM")
        self.ax_pwm.set_ylim(0, 420)
        self.ax_pwm.ticklabel_format(axis="y", style="plain", useOffset=False)
        self.ax_pwm.legend(self.l_pwm, ["PWM0", "PWM1", "PWM2", "PWM3"],
                           loc="upper left", fontsize=7, framealpha=0.6)
        self.marker_lines = []
        self.lines = [self.ax_top.plot([], [], color="#1f77b4", lw=1.0)[0],
                      self.ax_top.plot([], [], color="#ff7f0e", lw=1.0)[0],
                      self.ax_top.plot([], [], color="#d62728", lw=1.1)[0]]
        self.l_vz = self.ax_bottom.plot([], [], color="#9467bd", lw=1.2)[0]
        for ax_obj in (self.ax_est, self.ax_top, self.ax_bottom):
            ax_obj.grid(True, alpha=0.3)
        self.status = self.fig.text(0.01, 0.008, "等待数据…", fontsize=9)
        self.fig.subplots_adjust(left=0.09, right=0.92, top=0.93,
                                 bottom=0.08, hspace=0.28)
        # 保存三行布局和旧帧模式的两行布局；用元组复制，避免被 set_position 改写。
        self._pos3 = [tuple(ax.get_position().bounds) for ax in
                      (self.ax_est, self.ax_top, self.ax_bottom)]
        pos_est, pos_t, pos_b = self._pos3
        gap = pos_est[1] - (pos_t[1] + pos_t[3])
        height = (pos_est[1] + pos_est[3] - pos_b[1] - gap) / 2.0
        self._pos2 = [
            [pos_t[0], pos_b[1] + height + gap, pos_t[2], height],
            [pos_t[0], pos_b[1], pos_t[2], height],
        ]
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self.timer = self.fig.canvas.new_timer(interval=self.PLOT_MS)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _drain(self):
        while True:
            try:
                rec = self.worker.queue.get_nowait()
            except queue.Empty:
                return
            self.records.append(rec)
            self._update_baseline(rec)
            if len(self.records) > 30000:
                del self.records[:8000]

    def _set_estimate_row(self, show):
        """64 Hz 模式显示估计高度行；旧帧模式使用两行布局。"""
        if show:
            if not self.ax_est.get_visible():
                self.ax_est.set_visible(True)
                for ax_obj, pos in zip(
                        (self.ax_est, self.ax_top, self.ax_bottom),
                        self._pos3):
                    ax_obj.set_position(pos)
        elif self.ax_est.get_visible():
            self.ax_est.set_visible(False)
            if self.ax_pwm.get_visible():
                self.ax_pwm.set_visible(False)
            for ax_obj, pos in zip((self.ax_top, self.ax_bottom), self._pos2):
                ax_obj.set_position(pos)

    def _configure(self, mode):
        self.mode = mode
        self._set_estimate_row(mode == "baro64")
        if mode == "baro64":
            self.ax_est.set_ylabel("PWM（四路实际 + 均值）")
            self.ax_est.set_title("PWM、气压高度 HB 与相对压力")
            self.ax_est.set_ylim(0, 420)
            self.ax_est.legend(self.l_pwm4 + [self.l_est_height],
                               ["PWM0", "PWM1", "PWM2", "PWM3", "均值"],
                               loc="upper left", fontsize=7, framealpha=0.6)
            self.ax_top.set_title("")
            self.ax_top.set_ylabel("气压高度 HB (m，向上为正)")
            self.ax_bottom.set_ylabel("相对压力（起始停桨段，Pa）")
            self.ax_bottom.set_xlabel("板端相对时间 (s)")
            for ax_obj in (self.ax_top, self.ax_bottom):
                legend = ax_obj.get_legend()
                if legend is not None:
                    legend.remove()
        elif mode == "ab":
            self.ax_top.set_ylabel("相对高度 (m，向上为正)")
            self.ax_bottom.set_ylabel("融合垂速 vz (m/s，向上为正)")
            self.ax_bottom.set_xlabel("板端相对时间 (s)")
            self.ax_top.set_title("α–β 高度：HB / h_fused / h_out 与 vz")
            self.ax_top.legend(self.lines,
                               ["HB", "h_fused", "h_out"],
                               loc="lower center", bbox_to_anchor=(0.5, 1.005),
                               ncol=3, frameon=False, fontsize=9)
        elif mode == "height":
            self.ax_top.set_ylabel("相对高度 (m，向上为正)")
            self.ax_bottom.set_ylabel("融合垂速 (m/s，向上为正)")
            self.ax_bottom.set_xlabel("板端相对时间 (s)")
            self.ax_top.set_title("旧 BP/BV：三条高度与融合垂速")
            self.ax_top.legend(self.lines,
                               ["固定高度", "温补高度", "TwoStage"],
                               loc="lower center", bbox_to_anchor=(0.5, 1.005),
                               ncol=3, frameon=False, fontsize=9)
        else:
            self.ax_top.set_ylabel("原始压力计数")
            self.ax_bottom.set_ylabel("温补压力 (Pa)")
            self.ax_bottom.set_xlabel("板端相对时间 (s)")
            self.ax_top.set_title("旧 BC1：原始压力 / 温补压力")
            self.ax_top.legend([self.lines[0], self.l_vz],
                               ["原始压力", "温补压力"],
                               loc="lower center", bbox_to_anchor=(0.5, 1.005),
                               ncol=2, frameon=False, fontsize=9)

    def _pwm_avg(self, rec):
        """四路 PWM 都有值时返回平均值，否则返回 None。"""
        vals = [rec.get(f"pwm{i}") for i in range(4)]
        if not all(v is not None for v in vals):
            return None
        return sum(vals) / 4.0

    # 纯 B6 会话等待这段时间，避免 PM 还没到时由 B6 提前定值。
    BASELINE_PM_WAIT_S = 0.5

    def _update_baseline(self, rec):
        """起始连续停桨段锁存基准。

        本轮一旦收到有效 PM，就固定用 PM 的板端样本时间和同源 PWM；
        B6 不再参与基准判定。纯 B6 会话保留 B6 回退。
        进入 locked/missing 后直接返回，避免长采持续累积候选；
        仅允许 B6 暂定后首次收到有效 PM 时切换到 PM 一次。
        """
        if rec.get("kind") not in ("PM", "B6"):
            return
        p = rec.get("p_01pa")
        pwm = self._pwm_avg(rec)
        if p is None or pwm is None:
            return
        kind = rec["kind"]

        # 最终状态：只有 B6 暂定后首次收到有效 PM 才允许切到 PM。
        if self._baseline_state in ("locked", "missing"):
            if (not self._pm_seen and self._baseline_source == "B6"
                    and kind == "PM"):
                self._pm_seen = True
                self._baseline_state = "collecting"
                self._baseline_source = None
                self._baseline_candidates = []
                # 旧 B6 基准不能继续用于 PM 曲线；按首条 PM 重新判定。
                self._p0_01pa = None
            else:
                return

        if kind == "PM":
            if not self._pm_seen:
                # B6 暂定候选作废，进入 PM 模式；旧基准一并清空。
                self._pm_seen = True
                self._baseline_candidates = []
                self._p0_01pa = None
        elif self._pm_seen:
            # PM 模式下 B6 不参与基准判定。
            return

        self._baseline_candidates.append(
            (rec["rel_s"], kind, p, pwm))
        source = "PM" if self._pm_seen else "B6"
        chosen = [c for c in self._baseline_candidates if c[1] == source]
        chosen.sort(key=lambda x: x[0])
        if not chosen:
            return
        if source == "B6":
            if chosen[-1][0] - chosen[0][0] < self.BASELINE_PM_WAIT_S:
                return
        self._baseline_source = source
        stops = []
        for _, _, value, pw in chosen:
            if pw <= 5:
                stops.append(value)
                continue
            if stops:
                self._p0_01pa = statistics.median(stops)
                self._baseline_state = "locked"
            else:
                self._baseline_state = "missing"
            self._baseline_candidates = []
            return

    def _provisional_p0(self):
        """锁存前用所选数据源的起始停桨压力中位数显示。"""
        pm = [c for c in self._baseline_candidates if c[1] == "PM"]
        chosen = pm if pm else [
            c for c in self._baseline_candidates if c[1] == "B6"]
        chosen.sort(key=lambda x: x[0])
        stops = [value for _, _, value, pw in chosen if pw <= 5]
        return statistics.median(stops) if stops else None

    def _pm_records(self):
        """PM 行按板端相对时间排序，处理混合帧到达顺序。"""
        return sorted((r for r in self.records if r["kind"] == "PM"),
                      key=lambda r: r["rel_s"])

    def _pwm_records(self):
        """优先逐压力样本 PM，其次 B6，最后 K6。"""
        for kind in ("PM", "B6", "K6"):
            recs = sorted((r for r in self.records if r["kind"] == kind),
                          key=lambda r: r["rel_s"])
            if recs:
                return recs
        return []

    def _pwm_series(self, idx=None):
        """四路实际 PWM 或均值；按序号/时间缺口断线。"""
        recs = self._pwm_records()
        xs, ys, prev = [], [], None
        for rec in recs:
            x = rec["rel_s"]
            if prev is not None and (rec["seq"] != prev["seq"] + 1
                                     or x - prev["rel_s"] > GAP_S):
                xs.append(x)
                ys.append(float("nan"))
            if idx is None:
                vals = [rec.get(f"pwm{i}") for i in range(4)]
                value = (sum(vals) / 4.0
                         if all(v is not None for v in vals) else None)
            else:
                value = rec.get(f"pwm{idx}")
            ys.append(float(value) if value is not None else float("nan"))
            xs.append(x)
            prev = rec
        return xs, ys

    def _hb_series(self):
        """HB 优先 PM，其次 B6；有效且未过期才画，单位 m。"""
        recs = self._pm_records()
        if not recs:
            recs = sorted((r for r in self.records if r["kind"] == "B6"),
                          key=lambda r: r["rel_s"])
        xs, ys, prev = [], [], None
        for rec in recs:
            x = rec["rel_s"]
            if prev is not None and (rec["seq"] != prev["seq"] + 1
                                     or x - prev["rel_s"] > GAP_S):
                xs.append(x)
                ys.append(float("nan"))
            flags = rec.get("est_flags") or 0
            value = rec.get("hb_mm")
            ys.append(value / 1000.0
                      if (flags & 0x06) == 0x02 and value is not None
                      else float("nan"))
            xs.append(x)
            prev = rec
        return xs, ys

    def _rel_pressure_series(self):
        """温补压力相对起始停桨基准的变化，Pa；CSV 仍保留原始 p_01pa。"""
        recs = self._pm_records()
        if not recs:
            recs = sorted((r for r in self.records if r["kind"] == "B6"),
                          key=lambda r: r["rel_s"])
        if not recs:
            return [], []
        p0 = self._p0_01pa
        if p0 is None:
            if self._baseline_state == "missing":
                return [], []
            p0 = self._provisional_p0()
            if p0 is None:
                return [], []
        xs, ys, prev = [], [], None
        for rec in recs:
            x = rec["rel_s"]
            if prev is not None and (rec["seq"] != prev["seq"] + 1
                                     or x - prev["rel_s"] > GAP_S):
                xs.append(x)
                ys.append(float("nan"))
            value = rec.get("p_01pa")
            ys.append((value - p0) / 10.0
                      if value is not None else float("nan"))
            xs.append(x)
            prev = rec
        return xs, ys

    def _pm_stats(self):
        """PM 帧率、序号断点和丢帧数。"""
        recs = self._pm_records()
        if len(recs) < 2:
            return recs[-1] if recs else None, 0.0, 0, 0
        duration = recs[-1]["rel_s"] - recs[0]["rel_s"]
        rate = (len(recs) - 1) / duration if duration > 0 else 0.0
        gaps = lost = 0
        for a, b in zip(recs, recs[1:]):
            if b["seq"] != a["seq"] + 1 or b["rel_s"] - a["rel_s"] > GAP_S:
                gaps += 1
            if b["seq"] > a["seq"] + 1:
                lost += b["seq"] - a["seq"] - 1
        return recs[-1], rate, gaps, lost

    def _ab_series(self, key, bit):
        xs, ys, prev = [], [], None
        for rec in self.records:
            if rec["kind"] != "BH":
                continue
            x = rec["rel_s"]
            if prev is not None and (rec["seq"] != prev["seq"] + 1
                                     or x - prev["rel_s"] > GAP_S):
                xs.append(x)
                ys.append(float("nan"))
            flags = rec.get("valid", 0)
            ys.append(-rec[key] / 1000.0
                      if flags & bit and rec.get(key) is not None
                      else float("nan"))
            xs.append(x)
            prev = rec
        return xs, ys

    def _height_series(self, kind, key, bit):
        xs, ys, prev = [], [], None
        for rec in self.records:
            if rec["kind"] != kind:
                continue
            x = rec["rel_s"]
            if prev is not None and (rec["seq"] != prev["seq"] + 1
                                     or x - prev["rel_s"] > GAP_S):
                xs.append(x)
                ys.append(float("nan"))
            flags = rec.get("valid", 0)
            ys.append(-rec[key] / 1000.0
                      if flags & bit and rec.get(key) is not None
                      else float("nan"))
            xs.append(x)
            prev = rec
        return xs, ys

    def _vz_series(self):
        return self._height_series("BV", "vz_mm_s", 0x01)

    def _refresh(self):
        self._drain()
        if not self.records:
            return
        kinds = {r["kind"] for r in self.records}
        if kinds & {"PM", "B6", "K6", "BR", "BE", "BC", "BF"}:
            mode = "baro64"
        elif kinds & {"BH", "BI"}:
            mode = "ab"
        elif kinds & {"BP", "BA", "BV", "BS", "BT", "BM", "BZ", "B3"}:
            mode = "height"
        else:
            mode = "old"
        if self.mode != mode:
            self._configure(mode)
        now = self.records[-1]["rel_s"]
        if mode != "baro64":
            self.l_est_height.set_data([], [])
            if self.ax_pwm.get_visible():
                self.ax_pwm.set_visible(False)
        if mode == "baro64":
            self.ax_pwm.set_visible(False)
            self.lines[0].set_data(*self._hb_series())
            for line in self.lines[1:]:
                line.set_data([], [])
            for line, idx in zip(self.l_pwm4, range(4)):
                line.set_data(*self._pwm_series(idx))
            self.l_est_height.set_data(*self._pwm_series(None))
            self.l_vz.set_data(*self._rel_pressure_series())
            pm_last, pm_rate, pm_gaps, pm_lost = self._pm_stats()
            last = pm_last or self.worker.last_b6
            if last:
                p_abs = last.get("p_01pa")
                p_abs = p_abs / 10.0 if p_abs is not None else None
                temp_raw = last.get("temp_raw")
                temp_tick = last.get("temp_tick")
                ctrl_tick = last.get("pm_ctrl_tick")
                temp_valid = bool(pm_last and pm_last.get("pm_temp_valid"))
                if temp_valid and temp_tick is not None and ctrl_tick is not None:
                    temp_age = ((ctrl_tick - temp_tick) & 0xFFFFFFFF) / 24000000.0
                else:
                    temp_age = None
                fl = last.get("est_flags") or 0
                parts = []
                if p_abs is not None:
                    parts.append(f"绝对压力 {p_abs:.1f} Pa")
                else:
                    parts.append("绝对压力 —")
                if temp_raw is not None:
                    parts.append(f"温度 {temp_raw} LSB" +
                                 (f"，{temp_age:.2f}s 前"
                                  if temp_age is not None else ""))
                else:
                    parts.append("温度 —")
                parts.append(f"HB零点 {'就绪' if fl & 1 else '未就绪'}")
                if self._baseline_state == "missing":
                    parts.append("基准缺失")
                elif self._baseline_state == "locked":
                    parts.append("基准已锁")
                parts.append(f"PM {pm_rate:.1f} Hz，断点 {pm_gaps}，丢 {pm_lost}")
                if not pm_last:
                    parts.append("PM 缺失")
                msg = " | ".join(parts)
            else:
                msg = "等待 PM / B6…"
        elif mode == "ab":
            for line, (key, bit) in zip(
                    self.lines, (("hb_mm", 0x08), ("h_fused_mm", 0x01),
                                 ("h_out_mm", 0x01))):
                line.set_data(*self._ab_series(key, bit))
            self.l_vz.set_data(*self._ab_series("vz_mm_s", 0x01))
            msg = f"BH {self.worker.counts.get('BH', 0)} 条"
        elif mode == "height":
            for line, args in zip(
                    self.lines, (("BP", "fixed_h_mm", 0x01),
                                 ("BP", "rt_h_mm", 0x02),
                                 ("BV", "h_mm", 0x01))):
                line.set_data(*self._height_series(*args))
            self.l_vz.set_data(*self._vz_series())
            msg = f"BP {self.worker.counts.get('BP', 0)}  BV {self.worker.counts.get('BV', 0)}"
        else:
            recs = [r for r in self.records if r["kind"] == "BC1"]
            xs = [r["rel_s"] for r in recs]
            self.lines[0].set_data(
                xs, [r["raw_pressure"] / 1.0 for r in recs])
            self.l_vz.set_data(
                xs, [None if r["comp_01pa"] is None else r["comp_01pa"] / 10.0
                     for r in recs])
            for line in self.lines[1:]:
                line.set_data([], [])
            msg = f"BC1 {len(recs)} 条"
        # MK 是 K3 短按时间标记；每帧重画一次竖虚线，便于对齐台架动作。
        for line in self.marker_lines:
            try:
                line.remove()
            except Exception:
                pass
        self.marker_lines = []
        for rec in self.records:
            if rec["kind"] != "MK":
                continue
            for ax_obj in (self.ax_est, self.ax_top, self.ax_bottom):
                self.marker_lines.append(
                    ax_obj.axvline(rec["rel_s"], color="#666666",
                                   linestyle="--", linewidth=0.8))
        x0 = max(0.0, now - self.window)
        for ax_obj in (self.ax_est, self.ax_top, self.ax_bottom):
            ax_obj.set_xlim(x0, max(x0 + self.window, now))
            ax_obj.relim()
            ax_obj.autoscale_view(scalex=False, scaley=True)
        if self.worker.error:
            msg += f"  串口错误：{self.worker.error}"
        self.status.set_text(msg)
        self.fig.canvas.draw_idle()

    def _on_close(self, _event):
        self._closed = True
        try:
            self.timer.stop()
        except Exception:
            pass
        self.worker.stop()
        self.worker.join(timeout=2.0)
        print(f"高度/气压 CSV：{self.csv_path}")

    def run(self):
        self.build()
        try:
            if os.environ.get("BARO_COMP_HEADLESS"):
                # 主机回归：Agg 的 show() 会立即返回，这里等待采集时长，
                # 确保模拟串口和 CSV 写完再退出。
                deadline = time.time() + (self.duration or 0.2)
                while time.time() < deadline:
                    time.sleep(0.01)
                return
            self.plt.show()
        finally:
            if not self._closed:
                try:
                    self.timer.stop()
                except Exception:
                    pass
                self.worker.stop()
                self.worker.join(timeout=2.0)
                print(f"高度/气压 CSV：{self.csv_path}")


BARO_RAW_CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "tick", "seq",
    "raw_pressure", "gap",
]


def parse_baro_raw_line(line):
    p = line.strip().split(",")
    if len(p) != 4 or p[0] != "BR1":
        return None
    try:
        tick = int(p[1])
        seq = int(p[2])
        raw = int(p[3])
    except ValueError:
        return None
    if not (0 <= tick <= 0xFFFFFFFF) or seq < 0:
        return None
    return {"tick": tick, "seq": seq, "raw_pressure": raw}


def baro_is_gap(prev, rec):
    return (rec["seq"] != prev["seq"] + 1
            or rec["rel_s"] - prev["rel_s"] > GAP_S)


def baro_raw_plot_series(records):
    xs, ys = [], []
    prev = None
    for rec in records:
        x = rec["rel_s"]
        if prev is not None and baro_is_gap(prev, rec):
            xs.append(x)
            ys.append(float("nan"))
        xs.append(x)
        ys.append(rec["raw_pressure"])
        prev = rec
    return xs, ys


class BaroRawWorker(threading.Thread):
    """BR1 原始气压兼容采集线程。"""

    def __init__(self, source, csv_path, sample_queue, duration=0, clock=None):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = csv_path
        self.queue = sample_queue
        self.duration = duration
        if clock is None:
            from vf_monitor import TickClock
            clock = TickClock()
        self.clock = clock
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.seq_gaps = 0
        self.seq_lost = 0
        self.error = ""
        self.start_wall = time.time()
        self._buf = b""

    def stop(self):
        self.stop_event.set()

    def run(self):
        tmp = self.csv_path + ".tmp"
        prev = None
        try:
            with open(tmp, "w", newline="", encoding="utf-8-sig") as fp:
                writer = csv.DictWriter(fp, fieldnames=BARO_RAW_CSV_FIELDS)
                writer.writeheader()
                while not self.stop_event.is_set():
                    chunk = self.source.read()
                    if not chunk:
                        if self.duration and time.time() - self.start_wall >= self.duration:
                            break
                        time.sleep(0.01)
                        continue
                    self._buf += chunk
                    while b"\n" in self._buf:
                        raw, self._buf = self._buf.split(b"\n", 1)
                        line = raw.decode("ascii", errors="ignore").strip()
                        rec = parse_baro_raw_line(line)
                        if rec is None:
                            if line:
                                self.bad += 1
                            continue
                        now = time.time()
                        rel = self.clock.add(rec["tick"])
                        gap = 0
                        if prev is not None and baro_is_gap(
                                {"rel_s": prev["rel_s"], "seq": prev["seq"]},
                                {"rel_s": rel, "seq": rec["seq"]}):
                            gap = 1
                            self.seq_gaps += 1
                            if rec["seq"] > prev["seq"] + 1:
                                self.seq_lost += rec["seq"] - prev["seq"] - 1
                        rec["rel_s"] = rel
                        rec["gap"] = gap
                        writer.writerow({
                            "recv_s": round(now - self.start_wall, 6),
                            "recv_epoch": round(now, 3),
                            "rel_s": round(rel, 6),
                            "tick": rec["tick"], "seq": rec["seq"],
                            "raw_pressure": rec["raw_pressure"],
                            "gap": gap})
                        self.records += 1
                        prev = rec
                        try:
                            self.queue.put_nowait(rec)
                        except queue.Full:
                            pass
            os.replace(tmp, self.csv_path)
        except Exception as exc:
            self.error = str(exc)
            if os.path.exists(tmp):
                os.replace(tmp, self.csv_path)


class BaroRawPlot:
    """BR1 单曲线兼容类。"""

    def __init__(self, worker, csv_path, window=10.0, duration=0):
        self.worker = worker
        self.csv_path = csv_path
        self.window = window
        self.duration = duration
        self.records = []

    def build(self):
        import matplotlib
        if not os.environ.get("BARO_RAW_HEADLESS"):
            matplotlib.use("TkAgg")
        import matplotlib.pyplot as plt
        self.plt = plt
        self.fig, self.ax = plt.subplots(1, 1)
        self.line = self.ax.plot([], [])[0]
        self.timer = self.fig.canvas.new_timer(interval=200)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _refresh(self):
        while True:
            try:
                self.records.append(self.worker.queue.get_nowait())
            except queue.Empty:
                break
        if not self.records:
            return
        xs, ys = baro_raw_plot_series(self.records)
        self.line.set_data(xs, ys)
        now = self.records[-1]["rel_s"]
        x0 = max(0.0, now - self.window)
        self.ax.set_xlim(x0, max(x0 + self.window, now))
        self.fig.canvas.draw_idle()

    def run(self):
        self.build()
        self.plt.show()


BARO_COMP_CSV_FIELDS = [
    "recv_s", "recv_epoch", "rel_s", "tick", "seq", "raw_pressure",
    "temp_raw", "temp_tick", "comp_01pa", "valid", "gap",
]


class BaroCompWorker(threading.Thread):
    """旧 BC1 兼容采集线程，保留原 CSV 字段和断线统计。"""

    def __init__(self, source, csv_path, sample_queue, duration=0, clock=None):
        super().__init__(daemon=True)
        self.source = source
        self.csv_path = csv_path
        self.queue = sample_queue
        self.duration = duration
        if clock is None:
            from vf_monitor import TickClock
            clock = TickClock()
        self.clock = clock
        self.stop_event = threading.Event()
        self.records = 0
        self.bad = 0
        self.valid_count = 0
        self.invalid_count = 0
        self.seq_gaps = 0
        self.seq_lost = 0
        self.error = ""
        self.start_wall = time.time()
        self._buf = b""

    def stop(self):
        self.stop_event.set()

    def run(self):
        tmp = self.csv_path + ".tmp"
        prev_seq = None
        prev_rel = None
        try:
            with open(tmp, "w", newline="", encoding="utf-8-sig") as fp:
                writer = csv.DictWriter(fp, fieldnames=BARO_COMP_CSV_FIELDS)
                writer.writeheader()
                while not self.stop_event.is_set():
                    chunk = self.source.read()
                    if not chunk:
                        if self.duration and time.time() - self.start_wall >= self.duration:
                            break
                        time.sleep(0.01)
                        continue
                    self._buf += chunk
                    while b"\n" in self._buf:
                        raw, self._buf = self._buf.split(b"\n", 1)
                        line = raw.decode("ascii", errors="ignore").strip()
                        rec = parse_baro_comp_line(line)
                        if rec is None:
                            if line:
                                self.bad += 1
                            continue
                        now = time.time()
                        rel = self.clock.add(rec["tick"])
                        gap = 0
                        if prev_seq is not None and (
                                rec["seq"] != prev_seq + 1
                                or rel - prev_rel > GAP_S):
                            gap = 1
                            self.seq_gaps += 1
                            if rec["seq"] > prev_seq + 1:
                                self.seq_lost += rec["seq"] - prev_seq - 1
                        if rec["valid"]:
                            self.valid_count += 1
                        else:
                            self.invalid_count += 1
                        writer.writerow({
                            "recv_s": round(now - self.start_wall, 6),
                            "recv_epoch": round(now, 3),
                            "rel_s": round(rel, 6),
                            "tick": rec["tick"], "seq": rec["seq"],
                            "raw_pressure": rec["raw_pressure"],
                            "temp_raw": "" if rec["temp_raw"] is None else rec["temp_raw"],
                            "temp_tick": "" if rec["temp_tick"] is None else rec["temp_tick"],
                            "comp_01pa": "" if rec["comp_01pa"] is None else rec["comp_01pa"],
                            "valid": rec["valid"], "gap": gap})
                        self.records += 1
                        rec["rel_s"] = rel
                        rec["gap"] = gap
                        try:
                            self.queue.put_nowait(rec)
                        except queue.Full:
                            pass
                        prev_seq, prev_rel = rec["seq"], rel
            os.replace(tmp, self.csv_path)
        except Exception as exc:
            self.error = str(exc)
            if os.path.exists(tmp):
                os.replace(tmp, self.csv_path)


def baro_comp_plot_series(records):
    xs, raw_ys, comp_ys = [], [], []
    prev = None
    for rec in records:
        x = rec["rel_s"]
        if prev is not None and (rec["seq"] != prev["seq"] + 1
                                 or x - prev["rel_s"] > GAP_S):
            xs.append(x)
            raw_ys.append(float("nan"))
            comp_ys.append(float("nan"))
        raw_ys.append(rec["raw_pressure"])
        comp_ys.append(rec["comp_01pa"] / 10.0
                       if rec["valid"] and rec["comp_01pa"] is not None
                       else float("nan"))
        xs.append(x)
        prev = rec
    return xs, raw_ys, comp_ys


class BaroCompPlot:
    """旧 BC1 双图兼容类。"""

    def __init__(self, worker, csv_path, window=10.0, duration=0):
        self.worker = worker
        self.csv_path = csv_path
        self.window = window
        self.duration = duration
        self.records = []
        self._closed = False

    def build(self):
        import matplotlib
        if not os.environ.get("BARO_COMP_HEADLESS"):
            matplotlib.use("TkAgg")
        import matplotlib.pyplot as plt
        self.plt = plt
        self.fig, (self.ax_raw, self.ax_comp) = plt.subplots(2, 1, sharex=True)
        self.raw_line = self.ax_raw.plot([], [])[0]
        self.comp_line = self.ax_comp.plot([], [])[0]
        self.timer = self.fig.canvas.new_timer(interval=200)
        self.timer.add_callback(self._refresh)
        self.timer.start()

    def _refresh(self):
        while True:
            try:
                self.records.append(self.worker.queue.get_nowait())
            except queue.Empty:
                break
        if not self.records:
            return
        xs, raw, comp = baro_comp_plot_series(self.records)
        self.raw_line.set_data(xs, raw)
        self.comp_line.set_data(xs, comp)
        now = self.records[-1]["rel_s"]
        x0 = max(0.0, now - self.window)
        self.ax_raw.set_xlim(x0, max(x0 + self.window, now))
        self.ax_comp.set_xlim(self.ax_raw.get_xlim())
        self.fig.canvas.draw_idle()

    def run(self):
        self.build()
        self.plt.show()


def run_baro_comp(args, serial_source, pick_port):
    """--baro-comp 的统一入口；不预设动作时间，关窗保存 CSV。"""
    if args.csv:
        csv_path = args.csv
    else:
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        csv_path = os.path.join(root, "data", "logs",
                                f"baro_comp_{stamp}.csv")
    port_name = pick_port(args.port)
    source = serial_source(port_name, args.baud)
    q = queue.Queue(maxsize=8000)
    worker = HeightEstWorker(source, csv_path, q, args.duration)
    print(f"数据源：{port_name}（B6 + K6 + D7 + D8 + D9；旧 PM/BH/BI/BC1 仅作兼容）")
    print(f"高度/气压 CSV：{csv_path}")
    print("提示：B6 提供温补压力和 HB，K6 提供闭环高度/垂速；"
          "上图 K6 高度、中图 B6 HB、下图 K6 垂速；打开即采集，关窗保存。")
    worker.start()
    plot = HeightEstPlot(worker, csv_path, args.window, args.duration)
    try:
        plot.run()
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        worker.stop()
        worker.join(timeout=2.0)
        try:
            source.close()
        except Exception:
            pass
    print(f"高度/气压 CSV：{csv_path}（{worker.records} 条，"
          f"B6 {worker.counts.get('B6', 0)}，K6 {worker.counts.get('K6', 0)}，"
          f"D7 {worker.counts.get('D7', 0)}，D8 {worker.counts.get('D8', 0)}，D9 {worker.counts.get('D9', 0)}，无法识别 {worker.bad} 行）")
