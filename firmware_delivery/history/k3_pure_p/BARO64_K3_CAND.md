# 64 Hz 纯气压 K3 定高候选（3 秒高度低通，纯 P 历史对照）

> 当前候选见 `firmware_delivery/versions/hover166/`，锁存油门回退见
> `firmware_delivery/versions/cascade_pi/`。本文件是限幅高度 P 的纯 P
> 历史对照，保存在 `history/k3_pure_p/`。

## 镜像

```text
firmware_delivery\history\k3_pure_p\Robin_24G_Car_baro64_k3_cand.bin
firmware_delivery\history\k3_pure_p\Robin_24G_Car_baro64_k3_cand.elf
firmware_delivery\history\k3_pure_p\Robin_24G_Car_baro64_k3_cand.map
```

本轮只交付这一份 3 秒版候选。已有 64 Hz 纯诊断镜像
`versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.bin`、日常 baseline 和历史固件
保持原样，不随本候选改变。

## 构建开关

```text
C_BARO64_K3_CAND=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

K3 候选与 AutoAlt、旧 K3/TVF 定高、纯气压诊断镜像互斥；`FlightConfig.h`
在同时开启时直接编译失败。

## 估计器

复用 `Baro64Est` 的温补气压路径：

```text
压力：64 Hz，8 倍过采样
温度：1 Hz，1 倍过采样
零点：开机静置 8000 ms，至少 32 个有效样本
高度低通：τ = 3000 ms（K3 候选）
垂速低通：τ = 2000 ms
内部量纲：Q16 SI（m、m/s），向上为正
```

参数集中在 `FlightTuning.h`：

```text
C_BARO64_HEIGHT_TAU_MS       500   纯诊断版，保持原参数
C_BARO64_K3_HEIGHT_TAU_MS    3000  K3 候选
C_BARO64_VZ_TAU_MS           2000  两版共用
```

`Baro64Est_GetControl(now, ...)` 返回当前 h、vz、最后一条有效压力样本
tick，并用当前控制拍 tick 的无符号差判断有效/过期，覆盖 32 位 tick
回绕。实际预处理结果已核对：K3 候选展开为 `B64_HEIGHT_TAU_MS =
C_BARO64_K3_HEIGHT_TAU_MS`，纯诊断版展开为 `C_BARO64_HEIGHT_TAU_MS`。

## K3 行为

- 复用现有 K3 按键上升沿；长按或重复遥控包只触发一次。
- 已解锁、遥控和姿态有效、气压零点已建立且样本新鲜时，第一次按下 K3
  在同一控制拍锁存当前滤波高度和当前基础油门；首拍 `trim=0`，输出与
  切入前一致。
- 定高期间始终围绕这一次锁存的目标。没有切入垂速门槛、油门杆居中条件、
  杆控垂速、回中刹车和自动重锁高度。
- 高度 P 修正：`trim = -(h - target) / 819`，向上为正。低于目标加推力，
  高于目标减推力。修正限幅 ±40 个推力单位（约 18 PWM），每控制拍最多
  变化 1 个单位。垂速只用于记录，阻尼时间常数初值 0。
- 第二次按 K3 或气压失效：立即停止修正，并按每拍 4 个单位平滑交回手动。
- 急停、失联、指令超时、姿态故障和上锁仍由原 `FlightSafety` 优先处理；
  故障恢复后必须等下一次有效 K3 按键才重新进入。
- 定高输出先进入 `MotorMixer`，再由 `FlightSafety_Apply` 写四路 PWM。

参数：

```text
C_K3_HOLD_P_DIV          819   1 m 约 80 个推力单位
C_K3_HOLD_TRIM_LIMIT     40    约 18 PWM
C_K3_HOLD_TRIM_STEP      1     每拍修正变化
C_K3_HOLD_VZ_DAMP_MS     0     垂速阻尼关闭
C_K3_HOLD_RETURN_STEP    4     交回手动每拍步长
C_K3_HOLD_OUT_LIMIT      1000  内部油门限幅
```

## 诊断帧

B6 保持原格式不变，约 10 Hz：

```text
B6,tick_hex,seq,pwm0..3,hb_mm,h_mm,vz_mm_s,p_01pa,pressure_tick_hex,dt_ms,flags
```

新增 K6 帧，约 5 Hz：

```text
K6,tick_hex,seq,mode,exit,reject,flags,target_mm,h_mm,vz_mm_s,
   trim,base_thr,req_thr,pwm0,pwm1,pwm2,pwm3
```

- `mode`：0=手动，1=定高，2=交回；
- `exit`：1=上锁，2=气压失效，4=第二次按键；
- `reject`：5=未解锁，6=遥控无效，7=姿态未就绪，8=气压未就绪；
- `flags`：bit0 已解锁，bit1 遥控有效，bit2 姿态有效，bit3 气压有效；
- `target_mm`：锁存目标高度；
- `trim`：当前高度 P 修正；
- `base_thr`：切入时锁存的基础油门；
- `req_thr`：本拍请求油门；
- `pwm0..3`：`FlightSafety_Apply` 后的四路实际 PWM。

COM14 联合采集已能解析 K6 并写入 CSV 的 `k3_*` 列；B6 解析和曲线不受
影响。

## 主机验证

### 3 秒阶跃（实际 `Baro64Est.c`，64 Hz）

| 段 | 1 s | 3 s | 30 s | 30 s vz |
|---|---:|---:|---:|---:|
| +850 mm | 238 mm（28%） | 537 mm（63.2%） | 850 mm | 0 mm/s |
| 回零 | — | — | 0 mm | 0 mm/s |
| −850 mm | — | — | −850 mm | 0 mm/s |
| 再回零 | — | — | 0 mm | 0 mm/s |

30 s 约 10 个 3 s 时间常数，高度误差 ≤2 mm，垂速 ≤5 mm/s。1 s / 3 s
响应比例与 τ=3000 ms 的一阶滤波一致；原 500 ms 纯诊断版回归继续使用
原参数并通过。

### 板测 CSV 回放

同一份 `data/experiments/20261205_baro64_lift/raw/baro_comp_20261205_230831.csv` 经实际 C 回放：

```text
B6 温补压力点 1679 个，有效估计 1601 条，覆盖 172.0 s
```

主要抬放事件的 63% 响应（按事件起点计）：

| 事件 | 压力差 | 预期 Δh | 实测 Δh | t63 |
|---|---:|---:|---:|---:|
| 52 s 抬升 | −39 | +332 mm | +730 mm | 3.47 s |
| 77 s 放下 | +80 | −680 mm | −593 mm | 4.50 s |
| 97 s 抬升 | −70 | +599 mm | +699 mm | 3.85 s |

三处明显的桌面抬放/放下，63% 响应落在 3.5–4.5 s，符合 3 s 高度低通叠加
人手动作时间。37 s 附近约 0.3 m 的小抬升，压力阶跃后 3 s 高度约到最终
变化的 60%，4 s 约 63%。CSV 的 B6 压力点约为 10 Hz，压力本身有约
±20 个 0.1 Pa 的噪声，且相邻动作可能落在同一 10 s 观察窗内，因此
“预期 Δh”和 t63 只作量级对照；精确阶跃响应以上面的 64 Hz 实际 C
30 s 阶跃为准。

停稳窗口（每秒中位压力波动 ≤10 个 0.1 Pa，距事件 ≥9 s）：

| 窗口 | h 峰峰值 | h 标准差 | \|vz\| 中位 | \|vz\| 最大 |
|---|---:|---:|---:|---:|
| 29–36 s | 38 mm | 11.1 mm | 3 mm/s | 19 mm/s |
| 142–146 s | 50 mm | 14.5 mm | 10 mm/s | 15 mm/s |

停稳后垂速已回到零附近；3 s 高度低通仍会保留少量缓慢漂移，这是长
时间常数的预期表现。

回放命令：

```powershell
python tools\regression\replay_baro64_csv.py `
  data\experiments\20261205_baro64_lift\raw\baro_comp_20261205_230831.csv `
  --out data\experiments\20261205_baro64_lift\analysis\baro64_k3_3s_replay.csv
```

### 关键回归

```text
baro64_k3_step     +850/回零/−850 各 30 s，1 s/3 s 响应，垂速回零
k3_hold            切入点、非中位油门和有垂速时按键、首拍不跳变、
                   目标只锁一次、正反修正、限幅/限速、第二次按键、
                   气压失效、上锁退出
baro64_k3_flow     正常 FlightLoop 入口：解锁、切入、首拍、长按、
                   目标锁定、正反方向、第二次按键交回、气压过期、
                   失联和急停四路清零
baro64_ui          B6 兼容、K6 解析与 CSV 字段
完整 run_key_regression.ps1 通过
```

## 构建结果

```text
BIN：32116 字节
SHA256：601C78236174BB1D4541C1F58A6DCC7C1389F35F41B176CBAA1449B6BA589862
烧录地址：0x4000
结束地址：0x4000 + 32116 = 0xBD74
应用区上限 0xF000，剩余 12940 字节

静态 RAM：
retention 348 + data 12 + bss 2050 = 2410 字节（不含栈）
.bss 起始：0x841470
.bss 结束：0x841C72
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0x136 = 310 字节
```

配套 ELF/map 与 BIN 同次构建、同目录保存。

## 板测建议

1. 拆桨固定机身，上电静置至少 8 s，确认 B6 flags bit0/bit1 和 K6 flags
   bit3（气压有效）；
2. 解锁后保持非中位油门，短按 K3，确认 K6 `mode=1`、`target_mm` 等于
   当前高度、`trim=0`、首拍 `pwm0..3` 与切入前一致；
3. 抬放机身，确认低于目标时 `trim` 为正、高于目标时为负，四路 PWM 随之
   增减；机身回到目标附近后 `trim` 回到 0 附近；
4. 长按 K3 确认只进入一次；松开再按一次，确认 `mode=2` 后平滑回到手动；
5. 断开/遮挡气压或让样本过期，确认 `exit=2` 并交回手动；
6. 失联和急停时确认四路 PWM 立即为 0，定高不会重新接管。
