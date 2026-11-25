# IMU 浮点替换诊断

## 镜像

```text
firmware_delivery\diagnostics\Robin_24G_Car_imu_float_replace.bin
```

```text
31748 字节
SHA256 9724C4AE1E486375E08F7E266757877B16418EB0C80EE6F3AD80FAEC809F0DE5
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
Address: 0x841938
Length:  0x000001D8
mem 0x841938 0x1D8
```

长度 472 字节。先确认：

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
| `+0x160` | `replace_acc_cal_sum_ticks` | 加计校准累计 |
| `+0x164` | `replace_acc_cal_max_ticks` | 加计校准最大 |
| `+0x168` | `replace_gyro_cal_sum_ticks` | 陀螺校准累计 |
| `+0x16C` | `replace_gyro_cal_max_ticks` | 陀螺校准最大 |
| `+0x170` | `replace_alpha_sum_ticks` | 低通系数重算累计 |
| `+0x174` | `replace_alpha_max_ticks` | 低通系数重算最大 |
| `+0x178` | `replace_lpf_sum_ticks` | 低通更新累计 |
| `+0x17C` | `replace_lpf_max_ticks` | 低通更新最大 |
| `+0x180` | `replace_conv_sum_ticks` | 转回 mg/Q10 累计 |
| `+0x184` | `replace_conv_max_ticks` | 转回 mg/Q10 最大 |
| `+0x188` | `fixed_mul_ticks` | 固定向量 float 乘法耗时 |
| `+0x18C` | `fixed_div_ticks` | 固定向量 float 除法耗时 |
| `+0x190` | `bench_mul_count` | float 乘法次数 |
| `+0x194` | `bench_mul_sum_ticks` | float 乘法累计 |
| `+0x198` | `bench_mul_max_ticks` | float 乘法最大 |
| `+0x19C` | `bench_div_count` | float 除法次数 |
| `+0x1A0` | `bench_div_sum_ticks` | float 除法累计 |
| `+0x1A4` | `bench_div_max_ticks` | float 除法最大 |
| `+0x1A8` | `bench_i2f_count` | int→float 次数 |
| `+0x1AC` | `bench_i2f_sum_ticks` | int→float 累计 |
| `+0x1B0` | `bench_i2f_max_ticks` | int→float 最大 |
| `+0x1B4` | `bench_f2i_count` | float→int 次数 |
| `+0x1B8` | `bench_f2i_sum_ticks` | float→int 累计 |
| `+0x1BC` | `bench_f2i_max_ticks` | float→int 最大 |
| `+0x1C0` | `div_current_count` | 当前 64 位除法次数 |
| `+0x1C4` | `div_current_sum_ticks` | 当前 64 位除法累计 |
| `+0x1C8` | `div_current_max_ticks` | 当前 64 位除法最大 |
| `+0x1CC` | `div_recip_count` | 倒数近似除法次数 |
| `+0x1D0` | `div_recip_sum_ticks` | 倒数近似除法累计 |
| `+0x1D4` | `div_recip_max_ticks` | 倒数近似除法最大 |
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
