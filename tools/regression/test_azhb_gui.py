#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AZ/HB 解析、断点和双曲线的无窗口验证。"""
import os
import queue
import sys
from pathlib import Path

os.environ["AZHB_HEADLESS"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from azhb_monitor import parse_line, TickClock
from azhb_plot import AzHbPlot


def rec(kind, tick, seq, value, valid=1, zero=0):
    return {"kind": kind, "tick": tick, "seq": seq, "value": value,
            "valid": valid, "att_ready": 1 if kind == "AZ" else 0,
            "imu_valid": 1 if kind == "AZ" else 0,
            "zero_ready": zero, "pwm_max": 0, "full_max": 0,
            "remain_min": 0, "missed": 0, "az_drop": 0,
            "hb_drop": 0, "tx_drop": 0, "rel_s": 0.0}


def main():
    assert parse_line("kind,tick,seq") is None
    assert parse_line("AZ,1,2,3") is None
    assert parse_line("AZ,1,2,3,1,1,1,0,0,0,0,0,0,0,0") is not None
    clock = TickClock()
    a = clock.add(0xFFFFF000)
    b = clock.add(0x001000)
    assert b < 1.0 and a == 0.0, (a, b)

    class W:
        sample_queue = queue.Queue()
        error = None

        def stop(self):
            pass

        def join(self, timeout=None):
            pass

    w = W()
    plot = AzHbPlot(w, "unused.csv", 10)
    plot.build()
    plot.records = []
    x = 0.0
    for i in range(8):
        plot.records.append(rec("AZ", 0, i, 100 if i != 3 else 0,
                                1 if i != 3 else 0))
        plot.records.append(rec("HB", 0, i, -100 * i, 1, 1 if i > 1 else 0))
        plot.records[-2]["rel_s"] = x
        plot.records[-1]["rel_s"] = x
        x += 0.5
    # 人为插入缺样断点。
    plot.records[5]["rel_s"] = 3.0
    plot._drain()
    ax, ay = plot._series("AZ")
    hx, hy = plot._series("HB")
    assert any(__import__("math").isnan(v) for v in ay), "AZ 缺样/无效没有 NaN"
    assert ax and hx
    plot._refresh()
    print("PASS azhb gui: parse, wrap, invalid gap, two series")
    return 0


if __name__ == "__main__":
    sys.exit(main())
