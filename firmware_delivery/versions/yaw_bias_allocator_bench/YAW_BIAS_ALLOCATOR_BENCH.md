# 偏航零偏 / 分配计时联合台架诊断固件

本镜像用于同一块固定架和同一次 COM14 采集完成两段实验：

1. 偏航陀螺零偏测量：四路等 PWM 档位，记录 Z 轴原始/校正陀螺和 yaw 目标。
2. 持续饱和性能测量：正式控制路径下统计分配器和整拍耗时、饱和段和丢帧。

正式基线默认关闭诊断；本镜像用
`-DC_YAW_BIAS_ALLOC_BENCH=1` 单独构建。

## 镜像

```text
firmware_delivery/versions/yaw_bias_allocator_bench/Robin_24G_Car_Flash.bin
firmware_delivery/versions/yaw_bias_allocator_bench/Robin_24G_Car_Flash.elf
firmware_delivery/versions/yaw_bias_allocator_bench/Robin_24G_Car_Flash.map
```

- 烧录地址：`0x4000`
- BIN：39,284 字节，SHA256 `DCD17CDD4FC1F83BBCBC72022341A92E1C389D8BDF38259D36119BEBC6E772DC`
- ELF：138,977 字节，SHA256 `4C389E6B657D32C787A9F39583EA51134533F5F7B62C878170FEDEFEA38A5EB2`
- map：221,085 字节，SHA256 `B4A76216517A7584E80AAED15469875B8DC623C5CD83751E24D2448A9737540F`
- 构建：TC32 独立构建
  `python tools\build_tc32_flight.py --define=-DC_YAW_BIAS_ALLOC_BENCH=1`
- text 38,784；data 408；bss 2,286；BIN 末 `0xD974`；应用区余 5,772 字节。
- bss 末 `0x841D5E`；600 字节栈预留后空档 74 字节。实际栈和板上耗时待测。

## COM14 采集

```powershell
python tools\uart_sensor_monitor.py --yaw-bench --port COM14
```

CSV 默认写入仓库根目录 `data\logs\yaw_bench_年月日_时分秒.csv`。
同一份 CSV 用 `kind` 列区分 `YBS` 和 `YBA`，不适用字段留空。

## 操作顺序

1. 上电后保持**上锁**，四轴回中、油门低位。
2. 按遥控器“微调”键（key bit `0x0008`）一次：`关 → 偏航零偏测量`。
3. 低杆解锁。保持机身固定，按下面的自动档位采集：
   `停桨 → 176 → 停桨 → 230 → 停桨 → 176 → 停桨`。
   每段默认停桨 3 s、运行 3 s；换档前 500 ms 标记 `stable=0`，之后 `stable=1`。
4. 急停或上锁后，再按一次“微调”键：进入`持续饱和性能测量`。
5. 低杆重新解锁，在高低两档基础油门下组合打 roll/pitch/yaw，正反各保持一段。
6. 急停或上锁结束。模式切换只允许在上锁时进行；解锁时按键被忽略。

偏航零偏测量只采集 Z 轴陀螺和 yaw 目标，不加入新的零偏补偿。分析时用
`yaw_target_q10 == 0` 过滤掉打姿态杆的样本。当前 IMU 没有可直接读取的
温度，`temp_valid=0`、`temp` 留空。

## 帧格式与单位

板端时间戳为 `clock_time()` 原始 tick，24 MHz 下 1 µs = 24 tick。
`tick` 为 8 位十六进制；`seq` 为诊断帧序号，两段实验共用。

### YBS（偏航零偏样本，10 Hz）

```text
YBS,tick,seq,mode,phase,stable,setpoint,p0,p1,p2,p3,
    gz_raw,gz_q10,ytgt,temp_valid,temp
```

| 字段 | 单位/含义 |
|---|---|
| mode | 1=偏航零偏测量 |
| phase | 0/2/4/6=停桨，1/5=176 档，3=230 档 |
| stable | 1=当前档位已过 500 ms 过渡 |
| setpoint | 本拍命令的四路等 PWM |
| p0..p3 | FlightSafety 之后四路实际 PWM |
| gz_raw | 机体系 Z 轴陀螺原始 LSB |
| gz_q10 | 扣除现有固定零偏后的 Z 轴角速度，Q10 rad/s |
| ytgt | yaw 目标角速度，Q10 rad/s |
| temp_valid | 0=温度不可用；当前固定为 0 |
| temp | 温度原始值；不可用时为空 |

### YBA（分配/计时统计，10 Hz）

```text
YBA,tick,seq,mode,phase,lim,srp,syaw,seg,win,
    amean,amax,tmean,tmax,uamax,samax,utmax,stmax,
    sat,satrun,s1,s2,udrop,miss
```

| 字段 | 单位/含义 |
|---|---|
| mode | 2=持续饱和性能 |
| phase | 1=已解锁记录，0=未记录 |
| lim | 本拍 `MotorMixerOutput.limited` |
| srp/syaw | 实际保留比例，Q15 |
| seg | 0=全量，1=第一段，2=第二段 |
| win | 本窗口样本数（20 拍=100 ms） |
| amean/amax | 分配器耗时窗口均值/最大值，µs |
| tmean/tmax | 整拍耗时窗口均值/最大值，µs；含气压和 UART |
| uamax/samax | 未饱和/饱和分配器最大耗时，µs |
| utmax/stmax | 未饱和/饱和整拍最大耗时，µs |
| sat | 饱和拍累计 |
| satrun | 最长连续饱和拍数 |
| s1/s2 | 第一段/第二段实际使用拍数 |
| udrop | 诊断帧 UART 忙丢弃累计 |
| miss | 控制调度丢拍累计 |

## 验证状态

| 项目 | 状态 |
|---|---|
| 诊断关闭正式路径 | 通过。正式基线不编译诊断运行时代码，关键回归和正式 BIN 正常。 |
| 诊断全链回归 | 通过。上锁进入/锁定禁止切换、停桨/176/230/176、UART 忙控制继续、急停/失联清零、饱和模式走正式分配链。 |
| 帧解析回归 | 通过。YBS/YBA 字段、温度空值和非诊断帧拒绝。 |
| TC32 构建 | 通过。BIN 39,284 字节，应用区余 5,772；bss 末 `0x841D5E`，600 字节栈预留后空档 74；1 个既有 warning。 |
| 板测 | 待用户烧录 `0x4000` 后按上述顺序采集；板端分配器/整拍耗时、UART 丢帧和控制丢拍待实测。 |
