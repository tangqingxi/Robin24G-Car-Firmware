#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""COM14 `--baro-comp` 入口回归：混合 B6/K6、离中标志和 CSV 保存。

帧内高度单位 mm、垂速 mm/s、PWM 为原始占空比计数；离中标志
0x40/0x4C 表示 K3 闭环高度/垂速通道的超限状态。

用主机模拟串口调用 `uart_sensor_monitor.py --baro-comp` 的实际实现，
不打开真实 COM14。实际串口和板测由用户完成。
"""
import argparse
import contextlib
import csv
import io
import os
import queue
import subprocess
import sys
import tempfile
import time
from pathlib import Path

TOOLS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(TOOLS))
os.environ["BARO_COMP_HEADLESS"] = "1"

from baro_comp_monitor import run_baro_comp
from uart_sensor_monitor import ATT_CSV_FIELDS, AttitudeWorker


def _b6_line(tick, seq, hb, flags=3):
    return (f"B6,{tick:08X},{seq},120,121,122,123,{hb},0,0,"
            f"999900,{tick:08X},15,{flags}\n")


def _k6_line(tick, seq, mode, limit, h_mm, vz_mm_s, target_vz=0):
    return (f"K6,{tick:08X},{seq},{mode},0,0,11,0,{target_vz},"
            f"{h_mm},{vz_mm_s},8,150,258,158,{limit},258,0,"
            f"258,258,258,258\n")


class FakeSource:
    """按块返回混合 B6/K6 文本，之后保持空读，模拟串口持续无数据。"""

    def __init__(self):
        self.chunks = [
            _b6_line(0xFFFFFFFF, 1, 850).encode(),
            b"ATT t=500 rdy=1 q=23170/23170/0/0\n",
            _k6_line(0xFFFFFFFF, 1, 1, 0x40, 800, 100, 100).encode(),
            _b6_line(0xFFFFFFFE, 2, -100).encode(),
            _k6_line(0xFFFFFFFE, 2, 1, 0x4C, -90, -20, -20).encode(),
        ]
        self.i = 0

    def read(self):
        if self.i < len(self.chunks):
            chunk = self.chunks[self.i]
            self.i += 1
            return chunk
        time.sleep(0.01)
        return b""

    def close(self):
        pass


def test_cli_entry():
    """--baro-comp 出现在 CLI 帮助里，提示区分 B6 和 K6。"""
    result = subprocess.run(
        [sys.executable, str(TOOLS / "uart_sensor_monitor.py"), "--help"],
        capture_output=True, text=True, timeout=20,
        encoding="utf-8", errors="replace",
        env=dict(os.environ, PYTHONIOENCODING="utf-8"))
    assert result.returncode == 0, result.stderr
    text = result.stdout + result.stderr
    assert "--baro-comp" in text
    assert "B6 温补压力/HB" in text
    assert "K6 闭环高度/垂速" in text


def test_mixed_entry_csv():
    """模拟串口走实际入口，混合帧写入 CSV，离中 0x40/0x4C 保留。"""
    tmp = Path(tempfile.gettempdir()) / (
        f"baro_entry_{os.getpid()}_{time.time_ns()}")
    tmp.mkdir()
    path = tmp / "entry.csv"
    args = argparse.Namespace(
        csv=str(path), port="SIM", baud=115200, duration=0.3, window=5.0)
    source = FakeSource()
    stdout = io.StringIO()
    with contextlib.redirect_stdout(stdout):
        run_baro_comp(args, lambda port, baud: source, lambda port: "SIM")
    out = stdout.getvalue()
    assert "B6 提供温补压力和 HB" in out
    assert "K6 提供闭环高度/垂速" in out
    assert "B6 2，K6 2" in out
    assert "无法识别 0 行" in out

    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    kinds = [r["kind"] for r in rows]
    assert kinds.count("B6") == 2 and kinds.count("K6") == 2
    k6 = [r for r in rows if r["kind"] == "K6"]
    assert [r["k3_limit_flags"] for r in k6] == ["64", "76"]
    assert [r["k3_h_mm"] for r in k6] == ["800", "-90"]
    assert [r["k3_vz_mm_s"] for r in k6] == ["100", "-20"]
    b6 = [r for r in rows if r["kind"] == "B6"]
    assert [r["hb_mm"] for r in b6] == ["850", "-100"]
    path.unlink()
    tmp.rmdir()


def test_attitude_with_baseline_frames():
    """机载姿态模式能在 B6/K6 混合流里显示并记录角度。"""
    fp = io.StringIO()
    writer = csv.DictWriter(fp, fieldnames=ATT_CSV_FIELDS)
    writer.writeheader()
    worker = AttitudeWorker(None, None, None, queue.SimpleQueue())
    worker._handle_line(_b6_line(0, 1, 0).strip(), writer, None)
    worker._handle_line("ATT t=500 rdy=1 q=23170/23170/0/0", writer, None)
    worker._handle_line(_k6_line(0, 1, 0, 0, 0, 0).strip(), writer, None)

    assert worker.bad == 0 and worker.frames == 1
    assert worker.state == "姿态就绪"
    assert abs(worker.queue.get_nowait()["roll"] - 90.0) < 0.01
    fp.seek(0)
    row, = csv.DictReader(fp)
    assert row["t_ms"] == "500" and row["roll_deg"] == "90.00"


def main():
    test_cli_entry()
    test_mixed_entry_csv()
    test_attitude_with_baseline_frames()
    print("PASS baro-comp entry: CLI help, mixed B6/K6, 0x40/0x4C CSV")
    return 0


if __name__ == "__main__":
    sys.exit(main())
