# 带桨姿态估计 Kp 台架固件（ATTK v3，motor_on）

在 ATTK v2 停桨台架基础上允许正常低杆解锁，用遥控油门驱动四路等 PWM，
同时保持 0.5 / 1.0 / 2.0 三组姿态估计对比。姿态杆、姿态估计结果和 K3
定高都不参与电机输出。电机上电为零，重新收到遥控信号后仍须按原流程解锁。

## 镜像

```text
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.bin
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.elf
firmware_delivery/versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.map
```

- 烧录地址：`0x4000`
- BIN：36,820 字节，SHA256 `F707173820E6D0FF5592E9AEFD19E438C5FF7EA10B2128E6D5896586C9C5C43A`
- ELF：167,821 字节，SHA256 `3EC130F7FE0134754795725C2D6FEF58723B3E3154A7C8251181163E7C39C455`
- map：222,592 字节，SHA256 `4AA3C6B76411C20E327218795B3E026A874835296331B48A84A5D0F75BBCEE97`
- 构建：

```text
python tools\build_tc32_flight.py --define=-DC_ATT_KP_BENCH=1 --define=-DC_ATT_KP_MOTOR_ON=1 --define=-DC_FLIGHT_CONTROL_EN=1
```

- text 36,332；data 408；bss 2,350；BIN 末 `0xCFD4`；应用区余 8,236 字节。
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

默认打开 roll、pitch 两张图，三条曲线固定为 `Kp=0.5`（蓝）、`Kp=1.0`
（绿）、`Kp=2.0`（红）。界面同时显示实际四路 PWM、解锁状态、加速度模长、
跳拍、长间隔和整拍最大耗时。CSV 默认在 `data\logs\att_kp_*.csv`，包含
三组四元数/roll/pitch、同拍 IMU、实际 PWM、解锁、跳拍、长间隔和完整
32 位 dt_us。关闭窗口保存 CSV 并释放串口；`--no-plot` 只写 CSV。

监视器兼容旧版 v1（91 字节）和 v2（95 字节）帧；v3 在 v2 后追加四路
实际 PWM 和解锁状态。

## 一轮实验顺序

1. 机身固定、桨已装好，保持上锁，采一段停桨基准（PWM=0）。
2. 低杆解锁，低油门采一段；再升到悬停附近油门采一段。
3. 过程中用小的、明确的倾斜/平移动作制造加速度纠偏误差，用来比较
   三组估计的静止波动、回稳速度和假倾角。
4. 收油门、重新上锁或急停，最后停桨断电。

## Kp=2.0 的 TC32 定点修正

本版把 `Euler_UpdateKp()` 的纠偏乘法改为有界 32 位无符号乘法和对称舍入：

- 有效 Kp Q15 最大 65536，叉积误差最大 32768，乘积最大 2^31，放在
  `uint32` 内；
- Kp=1.0 的乘积是 `|ex|<<15`，Kp=2.0 是 `|ex|<<16`，2.0 纠偏量是
  1.0 的两倍；
- 不再使用 `long long` 乘法。`UserEuler.o` 和最终 ELF 的
  `Euler_UpdateKp` 路径均不引用 `__muldi3`；ELF 中剩余的 `__muldi3`
  调用来自正式 `RateTorque_Update` 的力矩换算，与本台架 Kp 路径无关。

## 上板验收：看四元数，不看 Kp 标签

单看 UART 帧里的 Kp 字段只能说明标签正确，不能证明 2.0 真的参与运算。
上板必须比较回传四元数：

1. 同一拍输入下，让机身做一个有明显加速度纠偏误差的动作（例如快速
   小幅倾斜后停住，或保持姿态的短距离平移）。
2. 在 CSV 中比较 `q1_*`（Kp=1.0）和 `q2_*`（Kp=2.0），或看两条绿色/
   红色 roll、pitch 曲线。
3. 两者必须出现可见差异；若完全重合，说明 2.0 没有实际生效，不能验收。
4. 同时确认 `kp1_q15=32768`、`kp2_q15=65536` 只是辅助检查，不作为
   2.0 生效的唯一证据。

## 验证

- `PASS attitude Kp: +err q2=81/163/326, -err q2=-81/-163/-326, Kp2=65536`。
- `PASS attitude Kp motor-on: throttle=60/190/235, attitude ignored, lock/link zero, ATTK v3 pwm`。
- `PASS attitude Kp bench v2: frames=28 kp=16384/32768/65536 gap=2/2 drop=2`（停桨基准逻辑）。
- `PASS attitude Kp parser: v1/v2/v3, 120ms dt, long_gaps, pwm, reject bad`。
- 样例窗口和 CSV 已实际打开；含 v3、解锁/PWM、120000 µs dt 和长间隔计数。
- 正式飞行固件和原停桨台架版保持原样。

板上实际噪声、回稳速度、假倾角和 Kp=2.0 四元数差异由用户采集确认。
