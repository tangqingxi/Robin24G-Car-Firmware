> **历史归档**：本包已由 200 Hz K3（10 Hz 高度/3 Hz 垂速）取代，
> 当前交付见 `firmware_delivery/versions/baro64_k3_200/`。本文件仅保留回退/追溯。

# 64 Hz 纯气压 K3 中位定高 / 杆量控垂速候选（hover166 版本包）

## 镜像

```text
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.bin
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.elf
firmware_delivery\versions\hover166\Robin_24G_Car_baro64_k3_cascade_hover166.map
```

`hover166` 是历史版本包名；本版已取消固定悬停 PWM 176 和切入过渡。
纯 P 候选、锁存油门 P–PI 回退和 64 Hz 电机诊断镜像不改动。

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

## 可调参数（FlightTuning.h 的“K3 定高与杆量控垂速”区域）

路径：
`telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h`

| 参数 | 默认值 | 单位 | 生效分支 |
|---|---:|---|---|
| `C_K3_HOLD_STICK_VZ_UP_MM_S` | 1500 | mm/s，正数幅值 | 离中满杆上升 |
| `C_K3_HOLD_STICK_VZ_DOWN_MM_S` | 500 | mm/s，正数幅值 | 离中满杆下降 |
| `C_K3_HOLD_STICK_CENTER_DEADBAND` | 30 | 油门杆量（±307 的绝对值） | 中位/离中判定 |
| `C_K3_HOLD_H_P_Q16` | 9830 | Q16，1/s（0.15 s⁻¹） | 新版 K3 中位直接 P×e_z |
| `C_K3_HOLD_VZ_UP_MM_S` | 100 | mm/s，正数幅值 | 仅历史锁存回退用；新版 K3 中位不使用 |
| `C_K3_HOLD_VZ_DOWN_MM_S` | 50 | mm/s，正数幅值 | 仅历史锁存回退用；新版 K3 中位不使用 |
| `C_K3_HOLD_VZ_P` | 4 | 1/s | 共用垂速环 |
| `C_K3_HOLD_VZ_I_NUM` | 1 | 分子 | 共用垂速环 |
| `C_K3_HOLD_VZ_I_DIV` | 10×控制频率 | 分母，1/s² | 共用垂速环，I=0.10 s⁻² |
| `C_K3_HOLD_HOVER_I_LIMIT_Q16` | 2571632 | Q16 m/s²，约 4g 状态行程 | 新版 K3 积分限幅 |
| `C_BARO64_K3_HEIGHT_FC_HZ` | 0.05305165 | Hz | K3/电机诊断高度；τ=1/(2πf)→3000 ms |
| `C_BARO64_VZ_FC_HZ` | 0.07957747 | Hz | 垂速两版共用；τ→2000 ms |
| `C_BARO64_HEIGHT_TAU_MS` | 500 | ms | 纯 64 Hz 诊断高度，保持原响应 |

截止频率可直接填小数 Hz；`Baro64Est.c` 在编译期按
`τ = 1000/(2πf_c)` 折算成整数毫秒（+0.5 四舍五入），逐样本只用整数
`alpha = dt/(τ+dt)`，TC32 逐样本路径不引入软浮点。纯 64 Hz 诊断高度
仍用 `C_BARO64_HEIGHT_TAU_MS=500 ms`，保持原响应。

积分限幅的含义：2571632 是 Q16 m/s² 的积分**状态**行程，约 4g；
最终 `a_cmd` 仍夹到 `C_K3_HOLD_ACC_LIMIT_Q16`（2g）。在 176 PWM
附近，2g 约相当于 ±176 PWM / ±386 杆量，足以覆盖悬停油门偏差；
多出的状态行程用于切入 P 初始化和饱和后的反向退积分。

正常 IDE 构建直接读取这些头文件默认值；改头文件后点 Build 即生效，
`makefile.targets` 会让 FlightTuning.h/FlightConfig.h 变化触发重编。

## 控制逻辑

### 进入与退出

- 第一次短按：目标高度按中位/离中状态处理，基础总油门取切入前的
  实际手动总油门；首拍输出与切入前一致。
- 第二次短按：从当前总油门按 `C_K3_HOLD_RETURN_STEP` 平滑交回手动。
- 气压失效交回、失联、急停、上锁路径保持；输出仍经过 MotorMixer
  和 FlightSafety。

### 中位定高

`|manual_throttle| <= C_K3_HOLD_STICK_CENTER_DEADBAND`：

- 首次进入中位或从离中回到中位时，只在切换沿锁存当拍估计高度一次；
- 继续停在中位时不再重复锁高；
- 目标垂速 = `C_K3_HOLD_H_P_Q16 × (z_ref_ned - z_ned)`，直接送入
  共用垂速 PI；
- 新版取消原先的 ±0.10/0.05 m/s 目标垂速限幅，也不再设置
  `limit_flags` bit0/bit1；历史锁存油门 P–PI 回退仍保留该限幅。

### 离中控垂速

`|manual_throttle| > 死区`：

- 绕过高度外环，高度误差不参与；
- 按超出死区的杆量线性映射：
  `目标 = 死区边缘 0 → 满杆 1.50 m/s 上升 / 0.50 m/s 下降`；
- 内部 NED 向下为正：上升映射为负，下降映射为正；
- 离中不使用高度外环，目标只由杆量映射决定。

### 共用垂速 PI

- 中位/离中共享同一个 PI 和积分状态，切换时不重置积分；
- `vz_err_ned = 目标垂速 - 当前估计垂速`；
- `a_cmd = Kp × vz_err_ned + I`，`Kp=4`，`I` 增益 0.10 s⁻²；
- 修正线性化使用**当前实际总 PWM**（切入基础 + 上一拍 PI 修正），
  不再使用固定 176 PWM；
- 总油门 = 切入基础总油门 + PI 修正；首拍按当拍 P 项反推
  `I = -P`，使 `P+I=0`，避免重复叠加切入 P 修正；
- 实际 PWM 到 60/330 且误差仍向同一方向推动时冻结积分和余数；
  误差反向时允许退回；修正变化率仍为每拍 1 个杆量单位；
- 总输出仍经 MotorMixer 实际边界和 FlightSafety。

## K6 与 CSV

K6 保持 22 列，格式不变：

```text
K6,tick_hex,seq,mode,exit,reject,flags,target_mm,target_vz_up_mm_s,
   h_mm,vz_mm_s,trim,base_thr,base_pwm,req_thr,limit_flags,
   hover_pwm,offset,pwm0,pwm1,pwm2,pwm3
```

- `limit_flags` bit6=1：离中杆量控垂速；bit6=0：中位定高；
- bit0/1：仅历史锁存回退的中位升/降限幅；新版 K3 中位不再置位；
  bit2 修正限幅；bit3 变化率；bit4 输出限幅；bit5 积分冻结；
- `target_vz_up_mm_s`：向上为正的目标垂速；中位来自高度 P×误差
  （不限幅），离中来自杆量映射；
- `vz_mm_s`：向上为正的估计垂速；`pwm0..3`：FlightSafety 后实际 PWM；
- `base_thr`：切入时的实际基础总油门；`trim`：PI 修正；
  `req_thr`：总请求油门；`base_pwm`：切入基础 PWM；
- `hover_pwm`：历史字段，本版记录切入基础 PWM；`offset` 固定 0；
- CSV 现有 `k3_limit_flags`、`k3_target_vz_up_mm_s`、`k3_h_mm`、
  `k3_vz_mm_s`、`k3_base_thr`、`k3_req_thr`、`k3_target_mm` 等列
  可直接区分两种模式，旧采集解析兼容。

## 主机验证

新版实际 C 回归覆盖：

- 中位切入首拍/首个控制拍连续，锁高一次；
- 满杆上升目标 = `C_K3_HOLD_STICK_VZ_UP_MM_S`（1500 mm/s），
  满杆下降 = `C_K3_HOLD_STICK_VZ_DOWN_MM_S`（500 mm/s）；
- 中位 10 m 高度误差时目标约 ±1499 mm/s，分别越过旧 -0.10/+0.05 m/s
  限速，方向正确，limit_flags bit0/bit1 不置位；
- 历史锁存回退仍保持 100/50 mm/s 目标限幅；
- 离中时改变高度误差，目标垂速不变；
- 离中回中锁存新高度，继续停中位不重复锁高；
- 离中/中位切换时基础油门不变、积分不重置、总油门每拍最多变化
  1 个杆量单位；
- 实际 PWM 到 330/60 时 bit5 冻结，误差反向后 bit5 清除且积分恢复；
- K6 bit6、target_vz、offset=0 和四路 PWM 透传。

滤波截止频率阶跃（实际 `Baro64Est.c`，8 s 零点 + 0.5 s 基线后
+850 mm HB）：

```text
默认 0.05305165 / 0.07957747 Hz：
  1 s h=245 mm vz=94 mm/s
  2 s h=419 mm vz=124 mm/s
  5 s h=695 mm vz=89 mm/s
  与改动前 8268bfd 的实际 C 逐点一致。
临时高度 0.1061033 Hz（1500 ms）：
  h=419/631/821 mm，高度响应变快。
临时垂速 0.1591549 Hz（1000 ms）：
  h 仍为 245/419/695 mm，vz=148/159/75 mm/s，垂速响应变快。
纯诊断 500 ms 高度低通 guard 不变。
```

完整 `run_key_regression.ps1` 通过，现有锁存 P–PI、纯 P、64 Hz 流程、
电机诊断和回放回归继续通过。

## IDE 增量验收

- 临时把 `C_K3_HOLD_STICK_VZ_UP_MM_S` 从 1500 改为 1400；
- IDE `Robin_24G_Car_Flash` 增量 Build 重编 84 个文件，含 K3Hold.c 和
  FlightLoop.c；`K3Hold.o` 出现 `0x00016666`（1400 mm/s 的 Q16 值），
  主机实际 C 目标变为 1400 mm/s；
- 恢复 1500/500 后再次增量 Build，重编 84 个文件，主机目标回到
  1500 mm/s；正式交付件按此 1500/500 构建。

IDE 构建 BIN（1500 验收件）：
`telink_b85m_platform_src1015/project/tlsr_tc32/tc122x/Robin_24G_Car_Flash/Robin_24G_Car_Flash.bin`
33732 字节，SHA256 `8E2B7A48CF1BCC9FB4E5889D15EE4FF7AC8624B0AFE53E7636CB4709AEFC7608`。
该 8E2B 是满杆限速验收件（Hz 入口和中位去限幅之前）；当前中位去限幅
已改变控制输出，正式 BIN/ELF 以本节下方 TC32 构建为准。
正式交付 BIN 使用 TC32 构建脚本，路径和 SHA 见下。

## 构建结果

```text
BIN：33572 字节
SHA256：F1B0EB6E8E4628E9803B3A9D548AFE64DAF2E07C3F2D8CFFFF9EA0D64C269358
ELF：161412 字节
map：303637 字节（与 BIN/ELF 同次构建）
烧录地址：0x4000
结束地址：0x4000 + 33572 = 0xC324
应用区上限 0xF000，剩余 11484 字节

text 33080 / data 408 / bss 2154
.bss 起始：0x841470
.bss 结束：0x841CDA
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0xCE = 206 字节
```

从源码提交 `2e3f0ba` 独立重建 BIN/ELF 与交付件逐字节一致；map 因
构建目录绝对路径不同会有 SHA 差异。本次中位去限幅改变了 BIN/ELF；
Hz 入口默认仍换算为 3000/2000 ms。

## 版本历史

- 旧固定悬停 176/500 ms 版：`f326e1c:firmware_delivery/versions/hover166/`
  （源码 `851c03d`）；175 基准版在 `dbaccc0`；166 基准 0.5 秒版在
  `d20fdd8`，2 秒版在 `a9f2f36`，旧 4 单位/拍版在 `3dd0c49`。
- Hz 截止频率入口接入：`9e2bce7`；默认仍为 3000/2000 ms。
- 中位去限幅：`2e3f0ba`；新版中位目标由 P×e_z 直接生成，不再做
  ±0.10/0.05 m/s 限幅；历史锁存回退保留 100/50。
- 当前交付目录只保留本新版 K3 定高/杆量控垂速、1500/500 满杆映射
  和 30 杆量死区版本。

## 板测建议

第一轮拆桨，重点检查：

1. 中位 190 PWM 附近短按 K3：基础总油门等于切入前手动油门，首拍
   四路 PWM 连续；K6 bit6=0，target_vz≈0；
2. 上推满杆：K6 bit6=1，target_vz≈+1500 mm/s，四路 PWM 朝加推力
   方向变化；回中后 bit6=0，重新锁存当前高度；
3. 下拉满杆：target_vz≈-500 mm/s，PWM 朝减推力方向变化；
4. 离中时高度误差不参与：K6 target_vz 只随杆量变化；
5. 中位制造较大高度误差时，K6 target_vz 可超过旧 100/50 mm/s，
   bit0/1 不应置位；拆桨观察实际 PWM 边界和 bit5；
6. 回中只锁一次新高度；继续停中位不应重复锁高；
7. 第二次短按 K3：总油门按每拍 4 单位平滑交回手动；
8. 实际 PWM 到 330/60 时 K6 bit5 置位，反向推杆后 bit5 清除。
