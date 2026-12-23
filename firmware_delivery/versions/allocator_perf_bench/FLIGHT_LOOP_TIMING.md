# 控制周期和气压采样诊断

仅限拆桨台架。D8 基于 D7 增加时序快照，定高四项增益为零。超时后仍可能自动恢复电机输出。不能用于飞行。正式基线、IDE 输出均保持原样。

## 采集

使用同目录的 D8 镜像，应用地址 0x4000。以项目根目录为工作目录，执行以下命令。

```powershell
python tools/uart_sensor_monitor.py --baro-comp --port COM12 --baud 115200
```

关窗后检查 D8、D7、B6 均有记录。数据在 data/logs/baro_comp_时间戳.csv，按 kind 区分。D7 镜像不发送 D8。原独立采集程序已归档，不用于 D8。

## 数据判读

先记录飞控上电静置，再记录遥控开机但未解锁的阶段。上次记录中首次延后早于解锁。优先比较未连接、连接后上锁、解锁零输出三种状态。若已复现，无需电机运行。

D8 在串口空闲时约每秒取 10 个完整控制拍。seq 是执行拍数低 16 位。ctrl_hz 用相邻快照拍数差除以时间差，missed_delta 是相邻快照间跳过的计划拍数。首帧或过长间隔留空。采样统计不能代替逐拍峰值。每 24 个计数为 1 微秒。

| CSV 字段 | 含义（耗时均为微秒） |
|---|---|
| entry_late_us | 入口相对计划的迟到量，低 16 位。满 5000 微秒后调度器重排下一拍 |
| rc_imu_us、attitude_est_us | 调度、遥控与安全检查至 IMU 读取完成，随后为姿态估计 |
| vertical_safe_us、manual_us、altitude_us | 垂向估计及安全检查、手动给定、垂直控制或保持 |
| thrust_us、att_ctrl_us、rate_ctrl_us | 姿态推力解算、姿态外环、角速度环 |
| allocator_us、pwm_us | 分配、PWM 换算和输出安全门 |
| baro_budget_us | PWM 后到下一拍的估计剩余时间，可为负。接近 1000 时以实际 step 和 defer 为准 |
| baro_us、telemetry_us | 气压服务和后续遥测处理 |
| loop_us | 本拍入口到常规遥测结束，含中断，不含 D8 自身组帧、拍间主循环和等待 |

step=6 表示到期但余量不足。若 entry_late_us 大而 loop_us 短，重点查主循环外工作和中断。若进拍准时但 baro_budget_us 小，按各段耗时排查。D7 的 defer 是累计延后次数，pressure_reads 是成功读取数，均保留低 16 位。D7 和 D8 独立采样，按时间对齐。诊断本身有开销，不能直接当作正式固件的耗时。

## 镜像校验

每个 BIN 的同名 ELF 和 map 来自同次构建。完整哈希见交付清单。D8 的 [临时源码差异](flight_loop_D8.patch) 相对本次工作区，仅供复核，不自动应用。

- Robin_24G_Car_D7_3B96B20F.bin，43604 字节，SHA256 `3B96B20F996AE70215FBE78765E6C98E4041B5232AB0D25A8D89F471449B0E8F`

- Robin_24G_Car_loop_timing_D8.bin，43972 字节，SHA256 `E43F0EE4A043C4AA521933D155BCF3CDB9FBC677D278EFEB20F7D9CA42CA22BC`

## D8 Fast 定点运算对比

仅拆桨台架。使用原 D8 采集命令。D8 Fast 在 D8 基础上仅应用 [控制算法差异](mc_fixed_fast.patch)，正式工程未应用。保留相同控制参数、计时点和软件 I²C。对照相同模式、解锁状态及 PWM 输出状态下的 att_ctrl_us、rate_ctrl_us、loop_us、baro_budget_us、ctrl_hz 和 step。压力超时断推及自动恢复逻辑未改。

主机回归通过。100 万组舍入、25 万组宽除法及 10 万拍控制对比通过。仿真时钟不反映实机耗时。

- Robin_24G_Car_loop_timing_D8_fast.bin，44004 字节，SHA256 `B5AA8B2512112CA14B156AF78249F373B22EB8725699ADE6EAEAE23026E36709`

## D9 第二轮优化和 IMU 分段计时

仅拆桨固定台架。定高四项增益仍为零，压力超时后可能断推并自动复转。沿用原采集命令和 data/logs。烧录地址 0x4000。

[相对 D8 Fast 的增量补丁](D9_fast2.patch) 将分配和 PWM 换算中的二次幂乘法改为跨字移位，统一分配、混控、PWM、角速度和定高的宽除法。保留商、余数、舍入及溢出检查，未调整 I²C 时序。

D9 与 D8 同长。第 1、2 号字按高半字在前依次记录四段耗时，每秒 24000000 计数。任一段超过 65535 计数则回退 D8，新增列留空。时间包含中断。

- pre_i2c_us 从本拍入口至调用读取接口，包括遥控处理。
- imu_i2c_us 为 i2c_read_regs_s1 读取 12 字节的耗时。
- imu_post_us 从接口返回至 ImuMeasure_Update 完成，包括解包、校准与滤波。
- 三段合计为 rc_imu_us，第四段为 attitude_est_us。

主机宽除法 100 万组及整环回放通过。实机耗时待测。静态区末 0x841D9E，预留 600 字节栈后余 10 字节，未测栈峰值。

- Robin_24G_Car_loop_timing_D9_fast2.bin，44084 字节，SHA256 1F960DB555A7CD06B699B937B599B03EA378FBB23AA3379D2917831371530625
