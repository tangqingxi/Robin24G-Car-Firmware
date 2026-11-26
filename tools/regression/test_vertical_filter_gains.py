#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证 tau_s -> Kh/Kv 及 Q16 量化，覆盖 1 Hz 和 8 Hz。"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vertical_filter_tau import gains_for_tau, gains_q16, Q16


def main():
    for period in (1.0, 0.125):
        for tau in (1.0, 2.0, 3.0):
            lam = math.exp(-period / tau)
            kh = 1.0 - lam * lam
            kv = (1.0 - lam) ** 2 / period
            got = gains_for_tau(tau, period)
            assert abs(got[0] - kh) < 1e-12
            assert abs(got[1] - kv) < 1e-12
            q = gains_q16(tau, period)
            assert q[0] == round(kh * Q16)
            assert q[1] == round(kv * Q16)
            assert 0 < q[0] < Q16
            assert 0 < q[1] < 32768
    # 1 Hz、tau=1 s 的已知量化结果。
    assert gains_q16(1.0, 1.0) == (56667, 26187)
    # 8 Hz 的 Kv 应随 1/T 增大，但保持 Q16 整数。
    k1 = gains_q16(1.0, 1.0)
    k8 = gains_q16(1.0, 0.125)
    assert k8[1] < k1[1]
    print("PASS vertical filter gains: 1 Hz / 8 Hz, Q16 quantization")
    return 0


if __name__ == "__main__":
    sys.exit(main())
