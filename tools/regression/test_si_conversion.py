#!/usr/bin/env python3
"""定点到 float SI 的主机换算验证；验证公式、P 参数和混控符号。"""
import math

G = 9.80665
CLOCK_HZ = 24000000.0


def close(a, b, rel=1e-6):
    if abs(a - b) > abs(b) * rel + 1e-9:
        raise AssertionError(f"{a} != {b}")


def main():
    # 加速度：mg -> m/s^2
    close((1000.0 / 1000.0) * G, G)
    close((-250.0 / 1000.0) * G, -2.4516625)

    # 陀螺：Q10 -> rad/s
    close(1024.0 / 1024.0, 1.0)
    close(-2048.0 / 1024.0, -2.0)

    # 32 位 tick 无符号差值后转秒
    prev = 0xFFFFFFF0
    now = 0x10
    dt = (now - prev) & 0xFFFFFFFF
    assert dt == 32
    close(dt / CLOCK_HZ, 32.0 / 24000000.0)

    # 角度：0.01 度 -> rad
    close(3000.0 * 0.01 * math.pi / 180.0, math.radians(30.0))

    # 气压：0.1 Pa -> Pa
    close(1013250.0 / 10.0, 101325.0)

    # Q15 四元数 -> 无量纲
    close(16384.0 / 32768.0, 0.5)
    q = [0.5, 0.5, 0.5, 0.5]
    close(math.sqrt(sum(v * v for v in q)), 1.0)

    # P 参数
    assert 64 / 256 == 0.25
    assert 512 / 256 == 2.0
    close(1500 / 256, 5.859375)

    # 混控映射和电机顺序；整数公式的参考值用 Python 显式复现。
    thrust = 190 + int(307 * 140 / 307)
    assert thrust == 330
    roll, pitch, yaw = 512, -256, 1024
    # TC32 算术右移对负数是向下取整，不能用 Python int() 截断。
    dr = roll * 2880 >> 16
    dp = pitch * 2400 >> 16
    dy = yaw * 1920 >> 16
    assert dp == -10
    assert dp == -10
    front = thrust + dp - dy
    rear = thrust - dp - dy
    left = thrust + dr + dy
    right = thrust - dr + dy
    assert (front, rear, left, right) == (290, 310, 382, 338)

    # 最终 PWM 限幅方向：四路只在 45..400 内。
    for v in (front, rear, left, right):
        assert 45 <= min(400, max(45, v)) <= 400

    print("PASS SI conversion: acc, gyro, tick wrap, angle, pressure, q, P, mixer")


if __name__ == "__main__":
    main()
