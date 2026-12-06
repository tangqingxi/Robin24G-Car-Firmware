# 64 Hz 纯气压 K3 悬停基准 PWM 176 串级定高候选（去 ±40 修正限幅，hover166 版本包）

## 镜像

```text
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.bin
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.elf
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.map
```

原锁存油门版 P–PI 镜像继续保留，供回退：

```text
firmware_delivery\versions\cascade_pi\Robin_24G_Car_baro64_k3_cascade_pi.bin
```

纯 P 候选和日常 baseline 未改动。

## 构建开关

```text
C_FLIGHT_CONTROL_EN=1
C_BARO64_K3_CASCADE_HOVER166=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

`C_BARO64_K3_CASCADE_HOVER166` 与 `C_BARO64_K3_CASCADE`（锁存油门
P–PI）和 `C_BARO64_K3_CAND`（纯 P）互斥，三选一。

## 参数

全部在 `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h`
的 K3 段：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `C_K3_HOLD_HOVER_PWM` | 176 | 定高固定悬停基础 PWM |
| `C_K3_HOLD_ENTRY_RAMP_MS` | 500 | 切入基础油门线性过渡时间，ms |
| `C_K3_HOLD_H_P_Q16` | 9830 | 高度 P = 0.15 s^-1 |
| `C_K3_HOLD_VZ_P` | 3 | 垂速 P = 3.0 s^-1 |
| `C_K3_HOLD_VZ_I_NUM` | 1 | 垂速 I 分子 |
| `C_K3_HOLD_VZ_I_DIV` | 10×控制频率 | 积分按控制拍折算 |
| `C_K3_HOLD_VZ_UP_MM_S` | 100 | 上升目标幅值，正数 mm/s |
| `C_K3_HOLD_VZ_DOWN_MM_S` | 50 | 下降目标幅值，正数 mm/s |
| `C_BARO64_K3_HEIGHT_TAU_MS` | 3000 | 高度低通，ms |
| `C_BARO64_VZ_TAU_MS` | 2000 | 垂速低通，ms |
| `C_K3_HOLD_TRIM_LIMIT` | 40 | 锁存油门版和纯 P 的修正限幅；悬停候选改用 `C_K3_HOLD_OUT_LIMIT` |
| `C_K3_HOLD_TRIM_STEP` | 1 | PI 修正每拍变化上限 |
| `C_K3_HOLD_RETURN_STEP` | 4 | 交回手动每拍步长 |

## 悬停杆量换算

`MotorMixer_Thrust` 的现有映射是：

```text
PWM = 190 + clamp(杆量, ±307) × 140 / 307
```

负数侧是向零截断，直接反算 176 会得到 -30，实际 PWM 为 177。控制器
在初始化时用 `MotorMixer_Thrust` 往返核对，最终悬停杆量为 -31，零修正
时基础 PWM 实际为 176。

## 切入与过渡

- 第一次按 K3 先按 NED 锁存当前估计高度，并保持首拍无跳变：
  首拍输出等于当时的手动油门，PI 修正从零开始。
- 切入时的手动油门只生成切入偏置：

```text
切入偏置 = 手动杆量 - 悬停杆量
```

  基础油门按 `C_K3_HOLD_ENTRY_RAMP_MS`（默认 500 ms）从切入杆量线性
  过渡到悬停杆量。插值用切入偏置和已走过的控制拍直接计算，不做逐拍
  递减，避免小偏置被取整卡住；过渡偏置与 PI 的 I 项分开。200 Hz 下
  500 ms 为 100 个控制拍。
- 190 PWM（杆量 0）切入时的实测基础 PWM：

| 时刻 | 控制拍 | 基础杆量 | 基础 PWM |
|---|---:|---:|---:|
| 0 s（切入首拍） | 0 | 0 | 190 |
| 0.25 s | 50 | -16 | 183 |
| 0.5 s | 100 | -31 | 176 |

- 定高输出：

```text
基础油门 = 切入杆量 + (悬停杆量 - 切入杆量) × 已走拍数 / 过渡拍数
请求油门 = 基础油门 + PI 修正
```

- 第二次按 K3 仍从当时输出按 `C_K3_HOLD_RETURN_STEP` 平滑交回手动；
  过渡途中退出也从当时基础油门交回。
- 悬停基准 PWM 也作为 PI 推力修正换算的基础 PWM，不随切入手动油门
  改变。

## 控制律与抗饱和

控制器内部 NED，向下为正：

```text
e_z        = z_ref_ned - z_ned
vz_ref_ned = clamp(Kh * e_z, -0.10, +0.05) m/s
vz_err_ned = vz_ref_ned - vz_ned
a_cmd_ned  = Kv * vz_err_ned + I
pwm_corr   = -176 * a_cmd_ned / (2g)
```

B6/K6 遥测继续向上为正。

悬停候选已去掉 ±40 杆量限幅：Q8 修正、整数修正和限幅标志都按
`C_K3_HOLD_OUT_LIMIT`（1000 杆量）限幅，实际可用行程仍由
`MotorMixer_Thrust(±307)` 和 FlightSafety 约束。抗积分饱和只看
叠加过渡偏置后的实际基础 PWM 是否到边界：

- 基础 PWM 到上限 330，仍要求加推力；
- 基础 PWM 到下限 60，仍要求减推力。

满足条件时冻结积分及余数；误差反向时允许退回。冻结时输出继续使用
冻结后的积分状态。锁存油门 P–PI 和纯 P 继续使用各自的 ±40 杆量限幅。
退出定高、第二次按键、气压失效和上锁都会清零积分及余数。

## K6 诊断

B6 保持原格式不变。悬停候选的 K6 为 22 列：

```text
K6,tick_hex,seq,mode,exit,reject,flags,target_mm,target_vz_up_mm_s,
   h_mm,vz_mm_s,trim,base_thr,base_pwm,req_thr,limit_flags,
   hover_pwm,offset,pwm0,pwm1,pwm2,pwm3
```

- `base_thr` / `base_pwm`：当前基础油门和对应实际 PWM，已叠加过渡偏置；
- `hover_pwm`：固定悬停基准 176；
- `offset`：当前过渡偏置，杆量单位；
- `req_thr`：请求油门（基础 + PI 修正）；
- `limit_flags`：bit0 上升限幅，bit1 下降限幅，bit2 悬停内部输出限幅
  （1000；锁存版仍为 ±40），bit3 变化率限制，bit4 输出限幅，
  bit5 积分冻结；
- `pwm0..3`：`FlightSafety_Apply` 后的四路实际 PWM。

这样可以在 CSV 中同时区分固定基准、当前基础、请求输出和四路实际 PWM。
原锁存油门 P–PI 的 K6 仍为 20 列，纯 P 仍为 17 列；COM14 采集按列数
兼容解析。

## 主机验证

实际 `K3Hold.c` 运行结果：

```text
悬停杆量反算：-31，MotorMixer_Thrust(-31) = 176

190 PWM 切入（杆量 0）：
  0 s（0 拍）基础杆量 0 / PWM 190；
  0.25 s（50 拍）基础杆量 -16 / PWM 183；
  0.5 s（100 拍）基础杆量 -31 / PWM 176。

手动杆量 -100（约 145 PWM）、-31（176 PWM）、100（约 235 PWM）：
  首拍输出都等于各自手动值，无跳变；
  零高度/垂速误差过渡结束后，基础都到 -31，PWM 都为 176。

固定悬停基准下的方向：
  低于目标：trim=+1，输出增加推力；
  高于目标：trim=-1，输出减小推力；
  实际下降 0.2 m/s：trim=+12，加推力刹车。

去掉 ±40 限幅后的加减推力（600 拍大误差/反向垂速）：
  加推力：trim=+321，out=290，PWM 322，I=-65536；
  减推力：trim=-311，out=-342，PWM 60，I=+42197，
    limit_flags=0x22（bit1 下降目标限幅 + bit5 积分冻结）。
  加推力方向修正已远超 +40；减推力方向远超 -40，并到达
  PWM 60 下限触发积分冻结。

过渡途中第二次按键：0.25 s 时 out=-16、mode=RETURN，之后平滑回到手动。
过渡途中气压失效/上锁：分别进入 RETURN(BARO_INVALID) 和
  OFF(DISARMED)，积分清零。

切入手动 -307、基础 PWM 贴 60：
  过渡前 3 拍要求减推力，I=0（冻结），base=-299 仍对应 PWM 60，
    limit_flags=0x28（bit3 变化率 + bit5 积分冻结）；
  基础离开 60 后 I=+963，limit_flags 清零，允许正常累积；
  误差反向后 I 从 963 退回 309，未继续冻结。

K6 首拍：base_thr=100，base_pwm=235，hover_pwm=176，
  offset=131，req_thr=100；
  K6 半程（0.25 s）：base_thr=34，offset=65。
```

完整 `run_key_regression.ps1` 通过，包括锁存油门 P–PI、纯 P、悬停基准
的入口/过渡中退出/气压过期/失联/急停回归。176 基准去掉 ±40 修正限幅
前，175 基准版在 `dbaccc0`（源码 `daeccdb`）；166 基准的 0.5 秒版在
`d20fdd8`（源码 `1339488`），2 秒版在 `a9f2f36`（源码 `a22e651`）；
更早的 4 杆量/拍快过渡版在 `3dd0c49`。当前交付目录只保留本 176 基准、
去 ±40 修正限幅、0.5 秒线性过渡版。

## 构建结果

```text
BIN：33380 字节
SHA256：01D354C0D8E1ED24AEC4176BA20323924116CFD5FAB410148D91F41777B14905
烧录地址：0x4000
结束地址：0x4000 + 33380 = 0xC264
应用区上限 0xF000，剩余 11676 字节

静态 RAM：
retention 348 + data 12 + bss 2170 = 2530 字节（不含栈）
.bss 起始：0x841470
.bss 结束：0x841CEA
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0xBE = 190 字节
```

K6 帧约 110 字节，`UART_DATA_LEN` 为 128。

## 板测建议

第一轮先拆桨，基本从中位 190 PWM 按 K3，重点检查接管、首拍无跳变、
过渡中第二次按键退出和基础 PWM 从 190 到 176 的 0.5 秒变化。

1. 上电静置至少 8 s，确认 B6/K6 气压有效；
2. 分别在低油门、接近悬停和较高油门下短按 K3，确认首拍四路 PWM 与
   切入前一致；
3. 保持零高度/垂速误差，确认 K6 `offset` 逐步归零、`base_thr` 到
   悬停杆量、`base_pwm` 到 176、`req_thr` 接近 176；
4. 抬放机身确认上下修正方向和 `trim`；下降较快时确认加推力；
   `trim` 可以超过 40，重点观察是否在需要时继续增大；
5. 切入低油门时确认基础 PWM 贴 60 期间 `limit_flags` bit5 置位、积分
   不增长；
6. 第二次按键、气压过期、失联和急停时确认交回和四路清零正常。
