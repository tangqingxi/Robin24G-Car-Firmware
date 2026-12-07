> **历史归档**：本包已由 200 Hz K3（10 Hz 高度/3 Hz 垂速）取代，
> 当前交付见 `firmware_delivery/versions/baro64_k3_200/`。本文件仅保留回退/追溯。

# 64 Hz 纯气压 K3 P–PI 串级定高候选（锁存油门回退版）

> 当前悬停 166 候选见
> `firmware_delivery/versions/hover166/BARO64_K3_CASCADE_HOVER166.md`。
> 本文件保留按切入手动油门锁存的 P–PI 版本，供回退和对照。

## 镜像

```text
firmware_delivery\versions\cascade_pi\Robin_24G_Car_baro64_k3_cascade_pi.bin
firmware_delivery\versions\cascade_pi\Robin_24G_Car_baro64_k3_cascade_pi.elf
firmware_delivery\versions\cascade_pi\Robin_24G_Car_baro64_k3_cascade_pi.map
```

原 P–P 串级镜像已按当前要求移除，不再作为回退版本。纯 P 候选
`Robin_24G_Car_baro64_k3_cand.bin` 和日常 baseline 未改动。

## 构建开关

```text
C_BARO64_K3_CASCADE=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

`C_BARO64_K3_CASCADE` 现在只对应 P–PI 串级。它与 `C_BARO64_K3_CAND`
（纯 P）互斥，也与 AutoAlt、旧 K3/TVF 定高和纯气压诊断镜像互斥。

## 坐标与符号

- 机身坐标 FRD，导航坐标 NED（向下为正）。
- `Baro64Est` 输出的 `h`、`vz` 向上为正；串级控制器入口只转换一次：

```text
z_ned  = -h_baro
vz_ned = -vz_baro
```

- 按 K3 时锁存 `z_ref_ned = -h_baro`。
- B6 和现有 COM14 界面继续使用向上为正。K6 的目标垂速在发送前转成
  向上为正，字段名为 `k3_target_vz_up_mm_s`。
- 上下速度上限在 `FlightTuning.h` 填正数幅值，控制器按 NED 符号应用。

## 控制律

```text
e_z        = z_ref_ned - z_ned
vz_ref_ned = clamp(Kh * e_z, -0.10, +0.05) m/s
vz_err_ned = vz_ref_ned - vz_ned
a_cmd_ned  = Kv * vz_err_ned + I
pwm_corr   = -base_pwm * a_cmd_ned / (2g)
trim       = pwm_corr 换算成推力杆量
```

- `Kh = 0.15 s^-1`，`Kv = 3.0 s^-1`，I = 0.10 s^-2。
- 上升目标限幅 `-0.10 m/s`（NED 负），下降目标限幅 `+0.05 m/s`（NED 正）。
- `a_cmd_ned` 为正表示要求向下加速，PWM 修正取负；为负表示要求向上
  加速，增加推力。
- 目标垂速为零时，实际下降使 `vz_err_ned` 为负，I 累积为负，输出加
  推力刹车；实际上升使 I 累积为正，输出减推力刹车。
- 推力修正沿用锁存的基础 PWM 线性化；最终修正仍受 ±40 杆量单位限幅和
  每拍 1 个单位的变化率限制，然后进入混控和 `FlightSafety`。
- 推力修正和输出用 Q8 定点保存，小于 1 个杆量单位的持续修正不会每次
  被整数取整吞掉。

## 积分抗饱和

积分更新使用 NED 垂速误差，并同时检查：

- 修正量是否到 ±40 杆量限幅；
- 实际可实现的基础 PWM 是否到边界。基础油门 ±307 对应
  `MotorMixer_Thrust(±307)`，即下限 60、上限 330。

到上限还要求加推力，或到下限还要求减推力时，冻结积分和余数；误差
反向时条件不成立，允许积分退回。冻结时控制输出继续使用冻结后的积分
状态。K6 `limit_flags` bit5 表示本拍是否发生积分冻结。

退出定高、第二次按键交回、气压失效和上锁都会清零积分及余数；重新
切入从 0 开始。

## K3 操作流程

- 复用原 K3 按键上升沿；长按或重复遥控包只触发一次。
- 已解锁、遥控和姿态有效、气压零点已建立且样本新鲜时，第一次按下 K3
  在同一控制拍锁存当前滤波高度和基础油门；首拍 `trim=0`，输出与切入前
  一致。
- 定高期间目标高度固定，不做杆控垂速、回中刹车或自动重锁。
- 第二次按 K3 或气压失效：立即停止修正，并按每拍 4 个杆量单位平滑交回
  手动。
- 急停、失联、指令超时、姿态故障和上锁仍由原 `FlightSafety` 优先处理。

## 参数位置

全部集中在 `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h`
的 K3 段，可直接修改：

| 参数 | 默认值 | 单位/说明 |
|---|---:|---|
| `C_K3_HOLD_H_P_Q16` | 9830 | 高度 P = 0.15 s^-1 |
| `C_K3_HOLD_VZ_P` | 3 | 垂速 P = 3.0 s^-1 |
| `C_K3_HOLD_VZ_I_NUM` | 1 | 垂速 I 分子 |
| `C_K3_HOLD_VZ_I_DIV` | 10×控制频率 | 积分按控制拍折算 |
| `C_K3_HOLD_VZ_UP_MM_S` | 100 | 上升目标垂速幅值，正数 mm/s |
| `C_K3_HOLD_VZ_DOWN_MM_S` | 50 | 下降目标垂速幅值，正数 mm/s |
| `C_BARO64_K3_HEIGHT_TAU_MS` | 3000 | 高度低通，ms |
| `C_BARO64_VZ_TAU_MS` | 2000 | 垂速低通，ms |
| `C_K3_HOLD_TRIM_LIMIT` | 40 | 推力修正限幅，杆量单位 |
| `C_K3_HOLD_TRIM_STEP` | 1 | 每拍修正变化上限，杆量单位 |
| `C_K3_HOLD_RETURN_STEP` | 4 | 交回手动每拍步长 |
| `C_K3_HOLD_PWM_SCALE` | 1285816 | Q16 加速度换 PWM，约 2g |

## 诊断帧

B6 保持原格式不变，约 10 Hz。

K6 约 5 Hz：

```text
K6,tick_hex,seq,mode,exit,reject,flags,target_mm,target_vz_up_mm_s,
   h_mm,vz_mm_s,trim,base_thr,base_pwm,req_thr,limit_flags,
   pwm0,pwm1,pwm2,pwm3
```

- `target_vz_up_mm_s`：目标垂速，向上为正；下降目标显示负值；
- `trim`：实际推力修正；`base_pwm`：基础油门对应的 PWM；
- `limit_flags`：bit0 上升目标限幅，bit1 下降目标限幅，bit2 修正限幅，
  bit3 变化率限制，bit4 输出限幅，bit5 积分抗饱和冻结；
- `pwm0..3`：`FlightSafety_Apply` 后的四路实际 PWM。

COM14 联合采集可解析 K6 并写入 `k3_*` CSV 列；B6 解析和曲线不受影响。

## 主机验证

以下结果是当前默认参数的实测值；主机测试按 `FlightTuning.h` 里的
P/I 和速度上限自动计算期望值，后续调参不需要改测试代码。

实际 `K3Hold.c` 运行结果：

```text
目标垂速为 0，实际下降 0.10 m/s 持续 1 s：
  积分 I=-655（约 -0.010 m/s²），trim=+7，加推力
目标垂速为 0，实际上升 0.10 m/s 持续 1 s：
  积分 I=+655（约 +0.010 m/s²），trim=-7，减推力

手动 -307、基础 PWM 已到 60，修正量未到 -40：
  继续要求减推力 1 s，I=0（冻结），trim=-2
  反向要求加推力 1 s，I=-655（允许重新累积）

手动 307、基础 PWM 已到 330：
  继续要求加推力 1 s，I=0（冻结），trim=+11
  反向要求减推力 1 s，I=+655（允许重新累积）

大幅下降：trim=+40，修正限幅置位；
  此后 100 拍积分保持 -1441 不变，bit5 积分冻结置位。
```

原有回归继续覆盖：正负高度误差达到两个目标垂速上限、小偏差比例、
下降过快加推力、上升过快减推力、首拍无跳变、目标只锁一次、长按只
触发一次、第二次按键交回、气压过期、失联和急停四路清零。积分在
第二次按键、气压失效和上锁后清零，重新切入从 0 开始。

完整 `run_key_regression.ps1` 和 TC32 构建通过。

## 构建结果

```text
BIN：33220 字节
SHA256：7AB64926B362B6398C565C82B9033D8B1B97445DD236E9FED3A8B9030E7403D2
烧录地址：0x4000
结束地址：0x4000 + 33220 = 0xC1C4
应用区上限 0xF000，剩余 11836 字节

静态 RAM：
retention 348 + data 12 + bss 2158 = 2518 字节（不含栈）
.bss 起始：0x841470
.bss 结束：0x841CDE
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0xCA = 202 字节
```

K3 K6 帧约 100 字节，`UART_DATA_LEN` 为 128。

## 板测建议

1. 拆桨固定机身，上电静置至少 8 s，确认 B6 flags bit0/bit1 和 K6 flags
   bit3；
2. 解锁后保持非中位油门，短按 K3，确认首拍 `trim=0`、`pwm0..3` 与切入
   前一致；
3. 目标垂速为零时抬放机身：下降时 `trim` 为正、PWM 增加；上升时
   `trim` 为负、PWM 减少；
4. 让飞机缓慢下降并保持，观察 `trim` 随积分逐渐增加；到基础 PWM 或
   修正限幅后，`limit_flags` bit5 置位、积分不再增长；
5. 大偏差时确认 `target_vz_up_mm_s` 到 +100/-50 限幅，bit0/bit1 置位；
6. 第二次按键、气压过期、失联和急停时确认交回仍正常、四路 PWM 清零。
