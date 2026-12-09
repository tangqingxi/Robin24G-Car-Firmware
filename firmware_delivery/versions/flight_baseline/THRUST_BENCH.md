# 拆桨总推力/四元数台架步骤与判据

镜像：`Robin_24G_Car_Flash.bin`，烧录 `0x4000`。**拆桨**、机身固定。

## 采集

```powershell
python tools\thrust_bench_log.py --port COM14
```

终端和 `data\logs\thrust_bench_*.log` 同时记录 FTB/FTA 文本帧。FTB 与
B6/K6/ATT 使用同一 `clock_time` 时间轴；ATT 仍以 10 Hz 给出估计四元数。
FTB/FTA 固定 100 ms 周期，实测约 150/81 字节，按字段上限约 219/123 字节，
正式 UART 缓冲 224 字节。

## 步骤

1. 上电，等待遥控链路和姿态就绪；保持上锁，确认 FTB `armed=0`、`pwm0..3=0`。
2. 低杆解锁；手动杆最低：`T=0`、四路 PWM=0；中位：`T=mg`、四路约 176；
   最高：`T=四路上限`、四路 400（允许模型取整 ±1）。
3. 分别打 roll/pitch 正反杆：四路差动方向与旧十字映射一致；打 yaw 杆：
   目标 Z 轴角速度和前馈出现，回中后前馈归零。
4. 按 K3 键接管：接管首拍 FTB `T`/四路 PWM 与切换前连续；中位锁高，
   低杆给下降目标，高杆给上升目标；气压失效或再次按键后平滑回手动。
   可以专门做一次“同一遥控包内先把油门改到中位、再按 K3”的切入，
   FTB 的 `k3_evt=1`、`k3_prev_cn` 与 `k3_first_cn` 应相同。
5. 急停、失联：四路立即清零并保持。

## 通过判据

- 手动最低杆即使有姿态误差，`pwm0..3` 全为 0。
- 中位四路约 176，最高四路 400；差动不改变共同总推力档位。
- K3 接管首拍和回切首拍的总推力连续，无重复叠加修正；同包改杆切入
  也继承上一拍请求总推力，当前油门只决定目标垂速。
- FTB 最近事件：按键退出 `k3_evt=2`、气压失效 `k3_evt=3`、
  上锁退出 `k3_evt=4`；事件前一拍和首拍推力都在帧里。
- FTA 的 `T_act`/`tau_act*` 与 FTB 实际 PWM 反算一致；未碰限时
  `dT/dtau` 接近 0，碰限时 `sat_hi_mask`/`sat_lo_mask` 标出对应电机。
- 四元数：ATT 的估计姿态与 FTB 的目标姿态/速率方向一致；重新解锁后
  期望偏航从当前估计初始化，不追赶停机前航向。
- 门禁：正式 ELF 不得出现 `__muldi3` 等 64 位乘除运行库调用；IoT Studio
  普通 Clean + Build 会在 post-build 自动执行同一门禁。

## FTB 字段（单位）

| 字段 | 含义 |
|---|---|
| mode / armed | 垂向模式 / 解锁 |
| thr,yaw,pitch,roll | 四轴杆量，约 ±307 |
| T | 请求总推力，Q16 N |
| tgt_roll,tgt_pitch | 姿态目标，0.01° |
| yaw_tgt_deg100 | 期望相对航向，0.01° |
| yaw_rate_tgt | 偏航目标角速度，Q10 rad/s |
| tgt_rate0..2 / meas_rate0..2 | 目标/实测三轴角速度，Q10 rad/s |
| tau0..2 | 目标力矩，Q20 N·m |
| limited | 分配饱和标志 |
| pwm0..3 | FlightSafety 后四路实际 PWM |
| estimate0..3 | 按 `K_F×PWM²` 反算的已分配推力**估算**，Q16 N |
| tmax_us | 控制拍最大耗时，µs |
| missed / udrop | 调度跳拍 / FTB UART 漏发 |
| k3_evt | 最近 K3 事件：0 无、1 接管、2 按键退出、3 气压失效退出、4 上锁退出 |
| k3_prev_cn / k3_first_cn | 事件前一拍/首拍请求总推力，0.01 N |
| k3_age_ms | 距事件发生的毫秒数 |

`e0..e3` 是按 `K_F×PWM²` 反算的**已分配推力估算值**，不是实测推力。
板端耗时、跳拍和 UART 漏发以 FTB 的 `tmax/missed/udrop` 为准，实机采集。

## FTA 分配诊断字段（单位）

FTA 与 FTB 同周期，用四路实际 PWM 反算分配结果，全部为模型估算。

| 字段 | 含义 |
|---|---|
| T_req / T_act / dT | 请求总推力 / 实际分配总推力 / 差额，Q16 N |
| tau_req0..2 | 请求 roll/pitch/yaw 力矩，Q20 N·m |
| tau_act0..2 | 按四路 PWM 反算的 roll/pitch/yaw 力矩，Q20 N·m |
| dtau0..2 | 实际分配力矩减请求力矩，Q20 N·m |
| sat_hi_mask / sat_lo_mask | 碰 PWM 400 / 45 的电机位图，bit0..3=前/后/左/右 |
| limited | 混控器至少一路被夹限 |

T≤0 时四路本来应为 0，不记入碰限位图。

## 分配通道说明

```text
通道 0 front  前   b + p − y   正 pitch 力矩
通道 1 rear   后   b − p − y   负 pitch 力矩
通道 2 left   左   b + r + y   正 roll 力矩、正 yaw 力矩
通道 3 right  右   b − r + y   负 roll 力矩、正 yaw 力矩
共同推力 b = T/4；逐路夹到 45..400 PWM，T≤0 时四路直接写 0。
```

反算关系：`τ_roll=(F_left−F_right)×roll 力臂`，
`τ_pitch=(F_front−F_rear)×pitch 力臂`，
`τ_yaw=κ×(F_left+F_right−F_front−F_rear)`。力臂、κ 和 `K_F` 全部来自
`flight/model.h`，与混控器同一组参数。
