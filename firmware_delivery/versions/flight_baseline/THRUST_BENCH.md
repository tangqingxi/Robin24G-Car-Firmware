# 拆桨总推力/四元数台架步骤与判据

镜像：`Robin_24G_Car_Flash.bin`，烧录 `0x4000`。**拆桨**、机身固定。

## 采集

```powershell
python tools\thrust_bench_log.py --port COM14
```

终端和 `data\logs\thrust_bench_*.log` 同时记录 FTB/FTA 文本帧。FTB 与
B6/K6/ATT 使用同一 `clock_time` 时间轴；ATT 仍以 10 Hz 给出估计四元数。
FTB/FTA 固定 100 ms 周期并从同一控制拍锁存，实测约 122/85 字节，
按字段上限约 195/146 字节，正式 UART 缓冲 200 字节。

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
5. 上锁中位后低杆解锁：分别试“解锁与 K3 同一遥控包”和“解锁、K3
   分包但落在同一控制拍”；两种情况 K3 都不得接管，四路必须为 0。
6. K3 低推力、零垂速误差（例如最低杆且实际垂速已等于下降目标）保持
   数秒，`trim`、积分和四路 PWM 不应漂移。
7. 急停、失联：四路立即清零并保持；FTA 不应把这次停机记为碰限。

## 通过判据

- 手动最低杆即使有姿态误差，`pwm0..3` 全为 0。
- 中位四路约 176，最高四路 400；差动不改变共同总推力档位。
- K3 接管首拍和回切首拍的总推力连续，无重复叠加修正；同包改杆切入
  也继承上一拍请求总推力，当前油门只决定目标垂速。
- 解锁首拍不接管 K3；上锁期间清零的请求推力不会被解锁或锁存的 K3
  短按带回来，上锁中位后低杆解锁两种情况四路都为 0。
- K3 低推力零误差长时间保持时 `trim` 不漂移、积分不增长、四路 PWM
  保持 0。
- FTB 最近事件：按键退出 `k3_evt=2`、气压失效 `k3_evt=3`、
  上锁退出 `k3_evt=4`；事件前一拍和首拍推力都在帧里。
- FTB 与 FTA 的 `now/seq` 相同，来自同一控制拍；UART 忙时 FTA 可晚
  一拍发送，但内容不变。FTA 的 `T_act`/`tau_act*` 与 FTB 实际 PWM
  反算一致；未碰限时 `dT/dtau` 接近 0，碰限时
  `sat_hi_mask`/`sat_lo_mask` 标出对应电机；上锁停机不记碰限。
- 四元数：ATT 的估计姿态与 FTB 的目标姿态/速率方向一致；FTB 的
  `yaw_tgt_deg100` 与实际控制 `q_yaw`/`q_des` 由同一份积分航向生成；
  重新解锁后期望偏航从当前估计初始化，不追赶停机前航向。
- 门禁：正式 ELF 不得出现 `__muldi3` 等 64 位乘除运行库调用；IoT Studio
  普通 Clean + Build 在生成 BIN 前执行同一门禁，失败时 make 停止且不
  留下可烧录 BIN。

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
| tmax_us | 控制拍最大耗时，µs |
| missed / udrop | 调度跳拍 / FTB UART 漏发 |
| k3_evt | 最近 K3 事件：0 无、1 接管、2 按键退出、3 气压失效退出、4 上锁退出 |
| k3_prev_cn / k3_first_cn | 事件前一拍/首拍请求总推力，0.01 N |
| k3_age_ms | 距事件发生的毫秒数 |

每路已分配推力估算已移到 FTA 的 `estimate0..3`；它们和 FTA 的
`T_act`/`tau_act*` 一样是按 `K_F×PWM²` 反算的**估算值**，不是实测推力。
板端耗时、跳拍和 UART 漏发以 FTB 的 `tmax/missed/udrop` 为准。

## FTA 分配诊断字段（单位）

FTA 与 FTB 从同一控制拍锁存，用四路实际 PWM 反算分配结果，全部为
模型估算；UART 忙时 FTA 可晚一拍发送，但仍是锁存拍的数据。

| 字段 | 含义 |
|---|---|
| now / seq | 与同一拍 FTB 相同的机载时间和序号 |
| armed | 本拍是否解锁；0 时不把四路 0 记为碰限 |
| T_req / T_act / dT | 请求总推力 / 实际分配总推力 / 差额，Q16 N |
| tau_req0..2 | 请求 roll/pitch/yaw 力矩，Q20 N·m，按 16 LSB 量化记录 |
| tau_act0..2 | 按四路 PWM 反算的 roll/pitch/yaw 力矩，Q20 N·m |
| dtau0..2 | 实际分配力矩减请求力矩，Q20 N·m |
| sat_hi_mask / sat_lo_mask | 碰 PWM 400 / 45 的电机位图，bit0..3=前/后/左/右 |
| limited | 混控器至少一路被夹限 |
| estimate0..3 | 每路已分配推力估算，Q16 N |

上锁停机、`T≤0` 时四路本来应为 0，不记入碰限位图。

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
