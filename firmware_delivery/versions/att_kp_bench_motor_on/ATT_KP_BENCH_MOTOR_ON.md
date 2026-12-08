# 带桨姿态估计 Kp 台架固件（ATTK v3，motor_on，2.0/6.0/10.0）

在 ATTK v2 停桨台架基础上允许正常低杆解锁，用遥控油门驱动四路等 PWM，
同时比较同一拍 IMU、同一 dt 下的三组 Mahony Kp：**2.0 / 6.0 / 10.0**。
三组各自独立估计；姿态杆、姿态估计结果和 K3 定高都不参与电机输出。
上电 PWM 为零，重新收到遥控信号后仍须按原流程解锁。

## 镜像

```text
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.bin
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.elf
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.map
```

- 烧录地址：`0x4000`
- BIN：35,412 字节，SHA256 `6D8A8C9E911B52DFC39A68BC7A3A1023B35E01490E74914ADB01B46904726435`
- ELF：166,383 字节，SHA256 `555D8FCC8B89EB42CB6A54EE39F1722C37C063F38768CCD0E860009C3B89CBAF`
- map：224,016 字节，SHA256 `8CBD590101317C3A713904088D6F602DD9E41A8B34A2C59C07D8206F486BF4C9`
- 构建：

```text
python tools\build_tc32_flight.py --define=-DC_ATT_KP_BENCH=1 --define=-DC_ATT_KP_MOTOR_ON=1 --define=-DC_FLIGHT_CONTROL_EN=1
```

- text 34,920；data 408；bss 2,350；BIN 末 `0xCA54`；应用区余 9,644 字节。
- bss 末 `0x841D9E`；600 字节栈预留后空档 10 字节。
- UART 缓冲 104 字节；ATTK v3 帧固定 104 字节。
- 1 个既有编译 warning。

## 解锁与停机

1. 上电四路 PWM 为 0；先恢复遥控链路。
2. 油门低于 `-250`、姿态杆回中、姿态估计就绪后按解锁键；高油门不能解锁。
3. 解锁后只使用油门：`MotorMixer_Thrust()` 把油门映射成基础 PWM，四路
   相同输出。姿态杆、姿态估计和 K3 定高不参与。
4. 停机：低杆重新上锁或按急停键；失联、遥控命令超时和上锁都会把四路
   清零。最后断开动力电源。

## COM14 采集

```powershell
python tools\uart_sensor_monitor.py --att-kp --port COM14
```

默认打开 roll、pitch 两张图，三条曲线固定为 `Kp=2.0`（蓝）、`Kp=6.0`
（绿）、`Kp=10.0`（红）。界面同时显示实际四路 PWM、解锁状态、加速度模长、
跳拍、长间隔和整拍最大耗时。CSV 默认在 `data\logs\att_kp_*.csv`，包含
三组四元数/roll/pitch、同拍 IMU、实际 PWM、解锁、跳拍、长间隔和完整
32 位 dt_us。关闭窗口保存 CSV 并释放串口；`--no-plot` 只写 CSV。

监视器兼容旧版 v1/v2/v3 帧；曲线标签按帧里的实际 Kp 更新，旧日志不会被
固定标签误读。

## 一轮实验顺序

1. 机身固定、桨已装好，保持上锁，采一段停桨基准（PWM=0）。
2. 低杆解锁，低油门采一段；再升到悬停附近油门采一段。
3. 过程中用小的、明确的倾斜/平移动作制造加速度纠偏误差，用来比较
   三组估计的静止波动、回稳速度和假倾角。
4. 收油门、重新上锁或急停，最后停桨断电。

## Kp=10.0 的 TC32 定点修正

本版把 `Euler_UpdateKp()` 的纠偏乘法改为分段的 32 位无符号乘法和
对称舍入：

- Kp 的 Q15 值为 65536/196608/327680（2.0/6.0/10.0），直接乘
  叉积误差会超过 32 位；
- 把 Kp 拆成高 15 位和低 15 位，分别与 `|ex|` 做有界 32 位乘法，
  再按 `(kp×ex)>>20` 合并；结果最大约 10240 Q10；
- 20 ms/200 Hz 下三组纠偏量按约 1:3:5 增长，不会被截断或夹到 2.0；
- 不使用 64 位乘法。`UserEuler.o` 和最终 ELF 的 `Euler_UpdateKp`
  路径不引用 `__muldi3`；ELF 中剩余的 `__muldi3` 调用来自正式
  `RateTorque_Update` 的力矩换算，与本台架 Kp 路径无关。

## 上板验收：看四元数，不看 Kp 标签

单看 UART 帧里的 Kp 字段只能说明标签正确，不能证明 6.0/10.0 真的参与
运算。上板必须比较回传四元数：

1. 同一拍输入下，让机身做一个有明显加速度纠偏误差的动作（例如快速
   小幅倾斜后停住，或保持姿态的短距离平移）。
2. 在 CSV 中比较 `q0_*`（Kp=2.0）、`q1_*`（Kp=6.0）和 `q2_*`
   （Kp=10.0），或看蓝/绿/红三条 roll、pitch 曲线。
3. 三者必须出现可见差异；若 6.0/10.0 与 2.0 完全重合，说明高 Kp
   没有实际生效，不能验收。
4. `kp0_q15=65536`、`kp1_q15=196608`、`kp2_q15=327680` 只作辅助检查。

## 验证

- `PASS attitude Kp: +err q2=326/982/1636, -err q2=-326/-982/-1636, Kp0/1/2=65536/196608/327680`。
- `PASS attitude Kp motor-on: throttle=60/190/235, attitude ignored, lock/link zero, ATTK v3 pwm`。
- `PASS attitude Kp bench v2: frames=28 kp=65536/196608/327680 gap=2/2 drop=2`。
- `PASS attitude Kp parser: v1/v2/v3, 120ms dt, long_gaps, pwm, reject bad`。
- `UserEuler.o` 无 `__muldi3` 引用；正式 `AttitudeEstimate_Update` 仍用
  `C_MAHONY_KP_Q15=16384`（0.5），正式飞行固件和原停桨台架版保持原样。
- 样例窗口和 CSV 已实际打开；三组标签为 2.0/6.0/10.0，含 v3、解锁/PWM、
  120000 µs dt 和长间隔计数。

板上实际噪声、回稳速度、假倾角和高 Kp 四元数差异由用户采集确认。
