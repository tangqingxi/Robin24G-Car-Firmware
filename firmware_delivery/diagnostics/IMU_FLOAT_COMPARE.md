# 无桨 IMU 浮点旁路对照

两份镜像来自同一源码树，只通过编译宏区分模式：

| 模式 | 镜像 | 字节 | SHA256 | g_float_probe |
|---|---|---:|---|---|
| 对照：关闭每拍探针 | `Robin_24G_Car_imu_float_control.bin` | 29972 | `D7636CFDCF1580D58434ECDD3C9EE0708C583EA1BFD2AB93997A73B992476848` | `0x841900` |
| 旁路：每拍 IMU float | `Robin_24G_Car_imu_float_bypass.bin` | 30628 | `3FD91E7EF026365EA1B8D7D44038B748C169D4AE546E9D9A70BA57CD4870CA78` | `0x841918` |

两版均：

```text
-DC_FLOAT_PROBE=1
-DC_FLOAT_PROBE_LIVE=0
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
烧录地址 0x4000
```

- 对照：`-DC_IMU_FLOAT_BYPASS=0`
- 旁路：`-DC_IMU_FLOAT_BYPASS=1`

## BDT 读取

对照：

```text
Address: 0x841900
Length:  0x00000114
mem 0x841900 0x114
```

旁路：

```text
Address: 0x841918
Length:  0x00000114
mem 0x841918 0x114
```

长度 260 字节。两版都先确认：

```text
magic == 0x464C4F54
```

## 固定向量

固定向量只在 `FloatProbe_Init` 中执行一次，位于 200 Hz 调度启动前。板端预期：

```text
fixed_mask = 0x1FF
fixed_pass = 1
mul64_pass = 1
mul64_hi = 0x23456789
mul64_lo = 0xABCDEF00
```

两版都必须满足上述固定结果。

## 同口径计时字段

| 偏移 | 字段 | 含义 |
|---:|---|---|
| `+0xBC` | `ctrl_late_max_ticks` | 控制拍开始最大迟到 tick |
| `+0xC0` | `ctrl_late_sum_ticks` | 控制拍迟到累计 tick |
| `+0xC4` | `ctrl_count` | 控制拍计数 |
| `+0xC8` | `missed_start` | 首次控制拍漏拍基线 |
| `+0xCC` | `new_missed_ticks` | 本次新增漏拍 |
| `+0xD0` | `bypass_count` | 旁路 IMU float 次数 |
| `+0xD4` | `bypass_sum_ticks` | 旁路 IMU float 累计 tick |
| `+0xD8` | `bypass_max_ticks` | 旁路 IMU float 最大 tick |
| `+0xDC` | `bypass_acc_mps2[3]` | 三轴 float 校准加速度 |
| `+0xE8` | `bypass_gyro_rad_s[3]` | 三轴 float 角速度 |
| `+0xF4` | `bypass_lpf_mps2[3]` | 三轴 float 低通输出 |
| `+0x100` | `bypass_dt_s` | 本拍浮点时间间隔 |
| `+0x104` | `bypass_cal_sum_ticks` | 校准累计 tick |
| `+0x108` | `bypass_cal_max_ticks` | 校准最大 tick |
| `+0x10C` | `bypass_lpf_sum_ticks` | 低通累计 tick |
| `+0x110` | `bypass_lpf_max_ticks` | 低通最大 tick |

原有控制/PWM 字段：

| 偏移 | 字段 |
|---:|---|
| `+0x48` | `ctrl_max_ticks`：控制拍入口到 PWM 写完最大耗时 |
| `+0x4C` | `remain_min_ticks`：PWM 写完距下一拍最小余量 |
| `+0x50` | `missed_ticks`：控制循环累计漏拍 |

对照模式中：

```text
bypass_count = 0
bypass_sum_ticks = 0
bypass_max_ticks = 0
probe_count = 0
```

旁路模式中：

```text
probe_count = 0
bypass_count 约等于有效 IMU 控制拍数；读失败拍不增加
```

## 旁路实现

`ImuFloatBypass_Run` 只写诊断区，不替换姿态估计输入：

- 原始加速度按原轴向和校准常数转 mg；
- `mg * 0.001 * 9.80665` 转 m/s²；
- 陀螺 Q10 / 1024 转 rad/s；
- 用本拍 `dt_ticks` 转秒后做一阶低通；
- 超过 100 ms 保持上一拍滤波值；
- 控制路径仍使用原 `ImuMeasure` 和 `AttitudeEstimate`。

## 构建命令

先生成 SoftFloat 库和临时工程：

```powershell
powershell -ExecutionPolicy Bypass -File tools\float_probe\build_acceptance.ps1 `
  -OutDir E:\tmp\imu_float_control `
  -Define '-DC_FLOAT_PROBE_LIVE=0 -DC_IMU_FLOAT_BYPASS=0'
```

旁路：

```powershell
powershell -ExecutionPolicy Bypass -File tools\float_probe\build_acceptance.ps1 `
  -OutDir E:\tmp\imu_float_bypass `
  -Define '-DC_FLOAT_PROBE_LIVE=0 -DC_IMU_FLOAT_BYPASS=1'
```

两份输出都从临时目录取，不覆盖现行飞行基线。

## 板端验收

1. 不装桨，分别烧录两份镜像。
2. 使用相同遥控输入和相同动作。
3. 读取固定字段，确认 `fixed_mask=0x1FF`、`fixed_pass=1`、`mul64_pass=1`。
4. 读取控制计时：
   - `ctrl_late_max_ticks`
   - `ctrl_max_ticks`
   - `remain_min_ticks`
   - `new_missed_ticks`
5. 旁路模式额外读取：
   - `bypass_count`
   - `bypass_sum_ticks / bypass_count`
   - `bypass_max_ticks`
6. 只有确认新增漏拍为 0、最小余量大于 0，才把 float IMU 输出接入姿态估计。

换算：

```text
us = ticks / 24
```
