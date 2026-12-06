# AZ 来源诊断（无桨 MotorDiag 增强版）

## 镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_azsrc_diag.bin
```

这是独立的无桨诊断镜像，不替换：

- 停转 A 组镜像 `Robin_24G_Car_height_estimation.bin`；
- 上一轮 `Robin_24G_Car_height_estimation_motor_diag.bin`。

仍然走正常手动飞控入口：手动油门、解锁、混控和 `FlightSafety` 不变；
α–β 和 AZ 来源只用于诊断，不进入姿态、混控或高度控制。

## 参考姿态与两路 AZ

在 `MotorDiag_OnImu` 内完成：

1. 当 **未解锁、姿态就绪、连续静止 0.5 s**（100 个 200 Hz 样本）后，
   把当前四元数复制到 `s_ref_q`，置 `ref_ready=1`；
2. 整轮实验不再更新这份参考姿态；即使之后电机转动、机身姿态变化也不更新；
3. 每个有效 IMU 拍，用同一份 `imu.acc_mg`（低通后三轴加速度）分别调用
   `VerticalAccel_Update`：
   - `AZ_live`：当前实时姿态 `q`；
   - `AZ_ref`：保存的参考姿态 `s_ref_q`；
4. 两路都乘 `C_AB_AZ_SCALE_Q16`，但**不扣** `b_fixed/b_online`，
   即“α–β 扣垂直零偏之前”的值；
5. `AZ_ref` 只写入 BZ 帧，绝不送入 `AlphaBetaAlt_OnImu`。

若上电后在参考姿态锁定前就解锁，`ref_ready` 会保持 0，BZ 的 `ref_n=0`；
此时不要开始正式实验，先停转等待参考锁定。

## 新增 BZ 帧

```text
BZ,tick_hex,seq,az_live_q16,az_ref_q16,ax_mg,ay_mg,az_mg,roll_cdeg,pitch_cdeg,az_n,ref_n,flags
```

- `az_live_q16` / `az_ref_q16`：100 ms 窗口均值，Q16 m/s²，
  已乘 α–β AZ scale，未扣垂直零偏；
- `ax_mg` / `ay_mg` / `az_mg`：同一 100 ms 窗口内低通三轴加速度均值，单位 mg；
- `roll_cdeg` / `pitch_cdeg`：BZ 快照时刻的横滚/俯仰，单位 0.01°；
- `az_n`：本窗口内 `AZ_live` 有效样本数；`ref_n`：`AZ_ref` 有效样本数；
- `flags`：
  - bit0 参考姿态已锁定；
  - bit1 本窗口有 AZ_live；
  - bit2 本窗口有 AZ_ref；
  - bit3 BZ 快照时已解锁；
  - bit4 BZ 快照时仍满足静止判定。

原有帧继续保留：

```text
BP,...             温补压力、温度
BH,...             HB/h_fused/h_out/vz
BI,...             residual、dt_baro、在线零偏
BM,...             实际四路 PWM、原始/去偏 AZ
BS/BT              over5、missed、tx_drop、整拍耗时
```

BZ 与 BM/BH/BI 使用同一个 10 Hz 快照 `tick/seq`；BP 用压力样本自己的 tick。
所有帧在同一板端 24 MHz 时间轴上，CSV 可直接按 tick/seq 对齐。

## CSV 新列

```text
az_live_q16,az_ref_q16,acc_ax_mg,acc_ay_mg,acc_az_mg,
roll_cdeg,pitch_cdeg,ref_n,az_src_flags
```

旧 BP/BV/BI/BH 日志仍可读取；BZ 只在这版新固件出现。

## COM14 采集

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14 --duration 150
```

三次“停转 → 怠速 → 停转”建议每次约 20 s 停转、10 s 怠速、20 s 停转，
中间留少量换段余量；总时长可按 150 s 采集。上位机仍只画
HB/h_fused/h_out 和 vz；AZ 来源、PWM、三轴加速度、横滚/俯仰在 CSV 中分析。

## 板测顺序

1. 拆桨，固定机身；固定方式三次保持一致。
2. 上电后 **不要先解锁**，停转静置，等 AB `valid=1`，并确认 BZ 的
   `flags bit0=1`（参考姿态已锁定）。
3. 停转约 20 s。
4. 手动怠速约 10 s，保持机身固定。
5. 停转约 20 s。
6. 上述停转→怠速→停转重复三次。
7. 用 BM 的实际 PWM 边沿标记每段怠速，不要用油门目标代替。

## 分析口径

- 用 BM 的 `pwm0..pwm3` 切分停转/怠速/停转三段；
- 对比 `az_live_q16` 和 `az_ref_q16`：若两者在电机转动时出现明显差异，
  说明实时姿态投影与参考姿态投影的来源不同；
- 同时看 `ax_mg/ay_mg/az_mg` 是否随 PWM 变化，区分“机体振动”与
  “气压/气流变化”；
- 看 `roll_cdeg/pitch_cdeg` 是否在怠速时被振动带偏；
- 比较停转段、怠速段、再次停转段的温补压力/HB、AZ 均值、vz 峰值；
- 观察 PWM 边沿后压力/HB 先动，还是 AZ/横滚俯仰先动。

本轮只做来源诊断，不改 A 组 α/β/Ki/τ_out；是否调参等三轮数据对比后再定。

## 构建结果

```text
BIN：36964 字节
SHA256：A52B1E25CF1D611A87B3B38CCA3A56BF8E96E6868C275E0E5AE3853847CDFB05
烧录地址：0x4000
结束地址：0x4000 + 36964 = 0xD064
上限 0xF000，剩余 8092 字节

静态 RAM：
retention 348 + data 12 + bss 2358 = 2718 字节（不含栈）

ELF：firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_azsrc_diag.elf
MAP：firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_azsrc_diag.map
```

构建命令：

```powershell
python tools\build_tc32_flight.py `
  --define=-DC_HEIGHT_EST_MOTOR_DIAG=1 `
  --define=-DC_FLIGHT_BARO_EN=1 `
  --define=-DFLIGHT_TUNING_GROUP=1
```

## 主机回归

- `motor_diag`：BP/BH/BI/BM/BZ/BS/BT 帧；BZ 参考姿态锁定后
  `ref_n>0`；两路 AZ 字段、三轴加速度、横滚/俯仰、帧长 <=90 字节；
  重复压力序号、停压过期行为；
- `height_est_monitor`：BZ 解析、CSV 新列、旧 BP/BV/BI 兼容；
- 关键回归子集通过。
