# IMU 浮点替换诊断

## 镜像

```text
firmware_delivery\diagnostics\Robin_24G_Car_imu_float_replace.bin
```

```text
30452 字节
SHA256 9C6F22E4C429A43B92017AA9BE6EF4972A8221DD3855BB131B0447ECE94A2FC8
烧录地址 0x4000
```

构建开关：

```text
-DC_FLOAT_PROBE=1
-DC_FLOAT_PROBE_LIVE=0
-DC_IMU_FLOAT_BYPASS=0
-DC_IMU_FLOAT_REPLACE=1
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
```

## 运行方式

每拍：

```text
ImuMeasure_ReadRaw
  -> ImuFloatReplace_Run
     -> float 加速度校准
     -> float 加速度低通
     -> float 陀螺零偏校准
     -> m/s²、rad/s
     -> 临时转回 mg、Q10
  -> AttitudeEstimate_Update
  -> 原控制、混控和保护逻辑
```

浮点替换只改变 IMU 预处理；姿态估计、控制和保护仍使用原实现。

## BDT 读取

```text
Address: 0x841924
Length:  0x00000160
mem 0x841924 0x160
```

长度 352 字节。先确认：

```text
magic == 0x464C4F54
```

固定向量在启动时执行一次：

```text
fixed_mask = 0x1FF
fixed_pass = 1
mul64_pass = 1
```

## 计时字段

| 偏移 | 字段 | 含义 |
|---:|---|---|
| `+0x114` | `replace_count` | 浮点预处理次数 |
| `+0x118` | `replace_sum_ticks` | 浮点预处理累计耗时 |
| `+0x11C` | `replace_max_ticks` | 浮点预处理最大耗时 |
| `+0x48` | `ctrl_max_ticks` | 整拍最大耗时 |
| `+0x4C` | `remain_min_ticks` | PWM 写完最小剩余 |
| `+0x50` | `missed_ticks` | 累计漏拍 |
| `+0xCC` | `new_missed_ticks` | 新增漏拍 |
| `+0xBC` | `ctrl_late_max_ticks` | 控制拍开始最大迟到 |

换算：

```text
us = ticks / 24
```

## 浮点输出字段

| 偏移 | 字段 |
|---:|---|
| `+0x120` | `replace_acc_mps2[3]` |
| `+0x12C` | `replace_gyro_rad_s[3]` |
| `+0x138` | `replace_lpf_mps2[3]` |
| `+0x144` | `replace_dt_s` |
| `+0x148` | `replace_acc_mg[3]` |
| `+0x154` | `replace_gyro_q10[3]` |

## 主机回放

测试：

```text
tools\float_probe\test_imu_float_replace.c
```

覆盖：

- FRD 三轴方向；
- 加速度校准和 m/s² 换算；
- 陀螺零偏和 rad/s 换算；
- 首拍低通初值；
- 100 ms 边界仍更新；
- 105 ms 边界保持；
- 读失败后恢复；
- 预处理计时累加。

实际结果：

```text
PASS replace replay: FRD, calibration, LPF, 100/105ms, recovery
```

## 板端验收

无桨烧录后确认：

```text
fixed_mask = 0x1FF
fixed_pass = 1
mul64_pass = 1
new_missed_ticks == 0
remain_min_ticks > 0
```

并记录：

```text
replace_max_ticks
ctrl_max_ticks
remain_min_ticks
new_missed_ticks
```

确认零新增漏拍且余量为正后，才继续接入姿态估计。
