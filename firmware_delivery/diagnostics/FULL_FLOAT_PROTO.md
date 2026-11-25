# 全浮点飞控原型诊断

## 镜像

```text
firmware_delivery\diagnostics\Robin_24G_Car_full_float_proto.bin
```

```text
30388 字节
SHA256 7B8150319721BE51ED041E856508405C45F2534C78B9F076C168FF8142DFC6FF
烧录地址 0x4000
```

构建开关：

```text
-DC_FULL_FLOAT_PROTO=1
-DC_FLOAT_PROBE=1
-DC_FLOAT_PROBE_LIVE=0
-DC_IMU_FLOAT_REPLACE=0
-DC_IMU_FLOAT_BYPASS=0
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
```

## 链路

```text
一次 t3488 六轴原始读取
  -> float 加速度校准、SI 和低通
  -> float 陀螺零偏校准、rad/s
  -> float 四元数姿态
  -> float 姿态外环
  -> float 角速度内环
  -> float 四路混控
  -> 诊断 PWM 计数
```

模块之间直接传浮点值；没有临时 mg/Q10/Q15 转换。气压保持关闭。

## 诊断锁定

该镜像不写真实电机：

- 四路 PWM 在计算完成后清零；
- 控制链仍完整运行；
- `full_count` 确认姿态就绪后完整链执行次数；
- 保护状态和 200 Hz 调度仍保留。

## BDT 读取

```text
Address: 0x841968
Length:  0x00000214
mem 0x841968 0x214
```

长度：532 字节。先确认：

```text
magic == 0x464C4F54
fixed_mask = 0x1FF
fixed_pass = 1
mul64_pass = 1
```

计时字段：

| 偏移 | 字段 | 含义 |
|---:|---|---|
| `+0x1D8` | `full_count` | 完整链执行次数 |
| `+0x1DC` | `full_imu_ticks` | 原始读取耗时 |
| `+0x1E0` | `full_att_ticks` | 浮点姿态耗时 |
| `+0x1E4` | `full_ctrl_ticks` | 浮点外环/内环耗时 |
| `+0x1E8` | `full_mix_ticks` | 浮点混控耗时 |
| `+0x1EC` | `full_total_ticks` | 本条链路总耗时 |
| `+0x1F0` | `full_max_ticks` | 本条链路最大耗时 |
| `+0x1F4` | `full_q[4]` | 浮点四元数 |
| `+0x204` | `full_pwm[4]` | 混控输出计数 |

整拍和调度：

| 偏移 | 字段 |
|---:|---|
| `+0x48` | `ctrl_max_ticks`：控制拍入口到 PWM 写完 |
| `+0x4C` | `remain_min_ticks`：写完 PWM 后最小余量 |
| `+0xCC` | `new_missed_ticks`：新增漏拍 |

换算：

```text
us = ticks / 24
```

## 主机回放

测试：

```text
tools\regression\test_full_float_replay.c
```

同一组原始 IMU 和遥控输入：

```text
max_q_diff   = 0.007587
max_pwm_diff = 63.939
```

回放说明：全浮点原型与定点控制结构、输入和手动油门相同；差异来自浮点姿态初值、低通和控制器实现。该结果只用于确认链路可执行，不代替板端时序。

## 板端验收

无桨烧录后确认：

```text
full_count > 0
fixed_mask = 0x1FF
fixed_pass = 1
mul64_pass = 1
ctrl_max_ticks < 120000
new_missed_ticks == 0
remain_min_ticks > 0
```

`full_count` 必须在姿态就绪后持续增加，避免只测到启动阶段或保护分支。

停止判据：

```text
ctrl_max_ticks >= 120000
或 new_missed_ticks != 0
或 remain_min_ticks == 0
```

出现任一条件即结束本轮 TC122x 全浮点迁移路线。

## 基线

```text
firmware_delivery\Robin_24G_Car_flight_control_baseline.bin
24516 字节
C4DE867D9C8C0B0937382EABF50DAFD307FD43BDA2994A98DE43473FEAAB07F2
0x4000
```

## 低通与长间隔差异

- 低通沿用 5305 µs 时间常数，采样间隔变化超过 50 µs 才重算系数；
- 超过 100 ms 的样本保持上一拍滤波值；
- 超过 100 ms 时四元数不推进，保留上一拍姿态；
- 与现行定点实现的差异是：定点 alpha 为 Q15 量化，浮点版为连续 float；定点低通和姿态更新对 Q 格式截断，浮点版保留小数。