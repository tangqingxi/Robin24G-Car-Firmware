# Z 轴三路来源诊断（独立版）

## 镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_z_diag.bin
```

这是独立于 AZ 来源诊断版的 Z 轴版本。它保留正常手动飞控入口、A 组 α–β 参数、
手动油门、混控和 `FlightSafety`；Z 轴统计只写 UART，不进入控制。

保留的既有镜像：

```text
Robin_24G_Car_height_estimation.bin                 停转 A 组
Robin_24G_Car_height_estimation_motor_diag.bin      上一轮 MotorDiag
Robin_24G_Car_height_estimation_azsrc_diag.bin      AZ 来源诊断
```

`VerticalAccel_UpdateQ` 和参考四分量存储仍保留在源码中，供 AZ 来源版使用；
本 Z 版通过 `C_HEIGHT_EST_Z_DIAG=1` 编译掉 BZ、参考姿态运行状态、双路 AZ、
横滚/俯仰和 X/Y 轴遥测，不占用这些诊断的 RAM。

## 新增 B3 帧

```text
B3,tick_hex,seq,pwm0,pwm1,pwm2,pwm3,raw_mean,pre_mean,post_mean,raw_min,raw_max,n,flags
```

- `tick_hex`、`seq`：与 BH/BI/BM 共用的 10 Hz 快照，同一板端时间轴；
- `pwm0..pwm3`：`FlightSafety_Apply` 后的实际四路 PWM，顺序 **LF/LB/RB/RF**；
- `raw_mean`：同一 100 ms 窗口内 `raw_acc[2]` 的均值，**保留 T-3488 芯片坐标下的有符号计数**，不翻符号、不换算 mg；
- `pre_mean`：`acc_pre_lpf_mg[2]` 的均值，轴向转换/校准后、软件低通前，单位 mg；
- `post_mean`：`acc_mg[2]` 的均值，软件低通后，单位 mg；
- `raw_min` / `raw_max`：同一窗口内芯片原始 Z 的最小/最大值，用于看削顶；
- `n`：本次窗口有效 IMU 样本数（200 Hz 下最多 20）；
- `flags`：bit0 本窗口有样本；bit1 表示 raw 仍是芯片坐标有符号计数（分析时再统一方向和单位）。

B3 不重复 BH/BI 的估计器内部量；频段仍是 100 ms。三路统计使用**同一个 IMU
样本**：`raw_acc[2]`、`acc_pre_lpf_mg[2]`、`acc_mg[2]`，不会跨样本拼接。

## 保留的帧

```text
BP,...             温补压力、温度、压力样本 tick
BH,...             HB/h_fused/h_out/vz
BI,...             residual、dt_baro、在线零偏
BM,...             实际 PWM、原始/去偏 AZ
BS/BT              over5、missed、tx_drop、整拍耗时
```

BP 的 `tick` 是压力样本自己的 tick，用于核对上一版出现的“气压更新长间隔”；
B3 的 PWM 也直接来自实际输出，可与 BP/BH/BI 按 tick 对齐。

## 上位机

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14 --duration 150
```

CSV 新增列：

```text
z_raw_mean,z_pre_mean,z_post_mean,z_raw_min,z_raw_max,z_n,z_flags
```

B3 和 BM 的 `pwm0..pwm3` 可用于分段；B3 的 `z_raw_mean` 是芯片坐标计数，
`z_pre_mean`/`z_post_mean` 是 mg。分析时可用 `z_flags` 的 bit1 确认 raw 坐标，
再决定是否翻符号或按现有比例换算。

## 板测顺序

1. 拆桨，固定机身；三次固定方式保持一致。
2. 上电停转，等 AB `valid=1`。
3. 停转约 20 s。
4. 手动怠速约 10 s。
5. 停转约 20 s。
6. 重复三次，总时长约 150 s。

用 B3/BM 的实际 PWM 边沿标记怠速起止。拆桨、固定机身和 `FlightSafety`
要求与上一轮一致。

## 分析口径

- 按 B3 的实际 PWM 分段：停转 1、怠速、停转 2；
- 比较三路 Z 的均值：`z_raw_mean` 看芯片原始计数，`z_pre_mean`/`z_post_mean`
  看 mg；若需要统一方向，先按 `z_flags` bit1 和 T-3488 轴定义翻转 raw；
- 看 `z_raw_min`/`z_raw_max` 是否在怠速时接近量程，判断是否削顶；
- 比较 `z_pre_mean` 与 `z_post_mean`，判断软件低通对振动的衰减；
- 用 PWM 边沿核对 B3 的 `n` 和 `z_raw_max` 是否先变化；
- 用 BP 的 `tick` 核对气压更新间隔，用 BS/BT 保留低频时序统计。

本轮不修改 A 组参数；Z 轴数据只用于判断振动来源和传感器/低通链路。

## 构建结果

```text
BIN：36324 字节
SHA256：2A44D77842E08E88DDA357F5A8966125455A725ADF5D899868717FE54BCE4004
烧录地址：0x4000
结束地址：0x4000 + 36324 = 0xCDE4
应用区上限 0xF000，剩余 8732 字节

静态 RAM：
retention 348 + data 12 + bss 2254 = 2614 字节（不含栈）

.bss 起始：0x841470
.bss 结束：0x841D3E
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0x6A = 106 字节
```

构建命令：

```powershell
python tools\build_tc32_flight.py `
  --define=-DC_HEIGHT_EST_MOTOR_DIAG=1 `
  --define=-DC_HEIGHT_EST_Z_DIAG=1 `
  --define=-DC_FLIGHT_BARO_EN=1 `
  --define=-DFLIGHT_TUNING_GROUP=1
```

配套：

- `Robin_24G_Car_height_estimation_z_diag.elf`
- `Robin_24G_Car_height_estimation_z_diag.map`

## 主机回归

- `motor_diag` 在 `C_HEIGHT_EST_Z_DIAG=1` 下通过：BP/BH/BI/BM/B3/BS/BT；
  三路 Z 均值、raw 最小/最大/样本数、PWM、帧长 <=88 字节；
- `height_est_monitor` 通过：B3 解析和 CSV 新列，旧 BP/BV/BI/BZ 兼容；
- 关键回归子集通过。
