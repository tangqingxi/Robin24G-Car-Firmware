#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Robin_24G_Car 串口协议（0x269A 六轴帧 / 0x269B 性能帧）的轻量解析与组帧

监视器（uart_sensor_monitor.py）和六面校准工具（accel_six_face_cal.py）共用本模块。
本模块只依赖标准库：不导入串口、numpy、matplotlib，也不涉及任何界面代码，
因此校准工具可以在没有绘图环境的情况下使用。

帧格式（多字节字段一律大端）：
  0x269A 六轴帧（27B）
    0:0x26 1:0x9A 2:seq 3~6:上电毫秒(u32)
    7~12:ax ay az(s16, 加速度原始计数)  13~18:gx gy gz(s16, 角速度原始计数)
    19~24:陀螺零偏(s16, 与 gx/gy/gz 同标度)  25:flags  26:校验和
  0x269B 性能帧（44B）：字段见固件 PerfMeas.c 文件头

加速度与角速度的原始计数标度（由固件量程决定）：
  - 加速度：2048 计数 = 1 g = 9.80665 m/s²，即约 208.9 计数/(m/s²)；
    例如 ax=2048 表示 +X 轴 1 g。
  - 角速度：16.4 计数 = 1 °/s，即约 939.6 计数/(rad/s)；
    例如 gz=16.4 表示 +Z 轴 1 °/s（约 0.01745 rad/s）。
  本模块只做字节到有符号整数的还原，换算为 SI 单位在各自的监视器中完成。
"""

import struct

# ---- 六轴波形帧 ----
FRAME_HEAD = b"\x26\x9a"
FRAME_LEN = 27
# ---- 性能统计帧 ----
PERF_HEAD = b"\x26\x9b"
PERF_LEN = 44


def build_frame(seq, t_ms, ax, ay, az, gx, gy, gz, bx, by, bz, flags):
    """
    按固件格式组一个 27 字节六轴帧（自测/模拟用）

    ax/ay/az 为加速度原始计数（2048 计数 = 9.80665 m/s²），
    gx/gy/gz 与 bx/by/bz 为角速度原始计数（16.4 计数 = 1 °/s），
    三者符号均为传感器轴向正方向，不做单位换算。
    """
    body = bytes([seq & 0xFF]) + t_ms.to_bytes(4, "big") + \
        struct.pack(">hhhhhhhhh", ax, ay, az, gx, gy, gz, bx, by, bz) + \
        bytes([flags])
    return FRAME_HEAD + body + bytes([sum(body) & 0xFF])


def build_perf_frame(seq, build_id, window_ms, task_cnt, task_avg, task_max,
                     imu_cnt, imu_avg, imu_max, late_max,
                     int_min, int_max, miss_win, miss_total, drop_total):
    """
    按固件格式组一个 44 字节性能统计帧（自测/模拟用，字段见 PerfMeas.c）

    window_ms 为统计窗口长度（ms）；task_* 与 imu_* 为任务/IMU 周期的耗时统计（µs）；
    late_max、int_* 为调度迟到与中断间隔（µs）；miss_/drop_ 为窗口内与累计的丢帧数。
    """
    body = bytes([1, seq & 0xFF]) + \
        int(build_id).to_bytes(4, "big") + \
        int(window_ms).to_bytes(2, "big") + \
        int(task_cnt).to_bytes(2, "big") + \
        int(task_avg).to_bytes(2, "big") + \
        int(task_max).to_bytes(4, "big") + \
        int(imu_cnt).to_bytes(2, "big") + \
        int(imu_avg).to_bytes(2, "big") + \
        int(imu_max).to_bytes(4, "big") + \
        int(late_max).to_bytes(4, "big") + \
        int(int_min).to_bytes(2, "big") + \
        int(int_max).to_bytes(2, "big") + \
        int(miss_win).to_bytes(2, "big") + \
        int(miss_total).to_bytes(4, "big") + \
        int(drop_total).to_bytes(2, "big") + \
        bytes([0])                      # 保留字节
    return PERF_HEAD + body + bytes([sum(body) & 0xFF])


class FrameParser:
    """
    增量解析串口字节流，产出 (类型, 帧字典)：
      'sensor' = 0x269A 六轴帧（27B），加速度/角速度为原始计数
      'perf'   = 0x269B 性能统计帧（44B），耗时单位 µs、窗口单位 ms
    两类帧可以任意交错。校验和按帧头之后、校验字节之前的字节累加取低 8 位；
    校验失败或帧头不认识时只丢弃 1 字节再重新搜索，避免一次误码吞掉后续正常帧。
    """

    def __init__(self):
        self.buf = bytearray()
        self.good = 0        # 已通过校验的六轴帧累计数
        self.good_perf = 0   # 已通过校验的性能帧累计数
        self.bad = 0         # 校验和错误的帧数（两类合计）
        self.t_ms_wrap = 0   # 设备上电毫秒回绕时累加的偏移（ms），保证时间轴单调
        self._last_t = None  # 上一帧的设备上电毫秒（ms），用于识别 32 位回绕

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            pos = self.buf.find(b"\x26")
            if pos < 0:
                self.buf.clear()            # 连帧头首字节都没有，整段数据无望同步
                break
            if pos > 0:
                del self.buf[:pos]
            if len(self.buf) < 2:
                break
            kind = self.buf[1]
            if kind == 0x9A:
                flen = FRAME_LEN
            elif kind == 0x9B:
                flen = PERF_LEN
            else:
                del self.buf[0]             # 不是已知帧头，滑一个字节再找
                continue
            if len(self.buf) < flen:
                break

            raw = bytes(self.buf[:flen])
            if (sum(raw[2:flen - 1]) & 0xFF) != raw[flen - 1]:
                self.bad += 1
                del self.buf[0]             # 校验失败：滑一个字节重新同步，防止误把数据区当帧头
                continue

            del self.buf[:flen]
            if kind == 0x9A:
                self.good += 1
                frames.append(("sensor", self._parse_sensor(raw)))
            else:
                self.good_perf += 1
                frames.append(("perf", self._parse_perf(raw)))
        return frames

    def _parse_sensor(self, raw):
        seq = raw[2]
        t_ms = int.from_bytes(raw[3:7], "big")

        # 设备侧上电毫秒是 u32（约 49.7 天回绕）；若本帧比上一帧倒退超过 2^31 ms，
        # 视为发生回绕而非时钟异常，累加 2^32 ms 偏移，保证绘图时间轴单调递增
        if self._last_t is not None and t_ms < self._last_t - (1 << 31):
            self.t_ms_wrap += 1 << 32
        self._last_t = t_ms
        t_ms += self.t_ms_wrap

        # 以下 9 个字段均为有符号原始计数，符号对应各传感器轴的正方向：
        # ax/ay/az 为加速度（2048 计数 = 9.80665 m/s²），
        # gx/gy/gz 为角速度（16.4 计数 = 1 °/s），
        # bx/by/bz 为陀螺零偏估计，标度与角速度相同，单位仍为计数
        ax, ay, az, gx, gy, gz, bx, by, bz = struct.unpack(">hhhhhhhhh", raw[7:25])
        return {
            "t_ms": t_ms,
            "seq": seq,
            "ax": ax, "ay": ay, "az": az,
            "gx": gx, "gy": gy, "gz": gz,
            "bx": bx, "by": by, "bz": bz,
            "flags": raw[25],
        }

    def _parse_perf(self, raw):
        """性能统计帧（字段偏移与固件 PerfMeas.c 文件头一致，全部大端）"""
        return {
            "ver": raw[2],
            "seq": raw[3],
            "build_id": int.from_bytes(raw[4:8], "big"),
            "window_ms": int.from_bytes(raw[8:10], "big"),
            "task_cnt": int.from_bytes(raw[10:12], "big"),
            "task_avg_us": int.from_bytes(raw[12:14], "big"),
            "task_max_us": int.from_bytes(raw[14:18], "big"),
            "imu_cnt": int.from_bytes(raw[18:20], "big"),
            "imu_avg_us": int.from_bytes(raw[20:22], "big"),
            "imu_max_us": int.from_bytes(raw[22:26], "big"),
            "late_max_us": int.from_bytes(raw[26:30], "big"),
            "int_min_us": int.from_bytes(raw[30:32], "big"),
            "int_max_us": int.from_bytes(raw[32:34], "big"),
            "miss_win": int.from_bytes(raw[34:36], "big"),
            "miss_total": int.from_bytes(raw[36:40], "big"),
            "drop_total": int.from_bytes(raw[40:42], "big"),
        }
