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
- BIN：40,356 字节，SHA256 `1D9BB6FBCB0BF0A5DABEBC97A778BF30D5860FFA553E67E2C7631204A021FDF4`
- ELF：140,800 字节，SHA256 `F4827BF32271271A48EB18F18915ED8373580484FF9B969CEE8ACF82F9523374`
- map：225,033 字节，SHA256 `46D16A6CFA2628444E139188F5B7E6A47BEC85E1969FCC0DCABBA27B5E70655B`
- 构建：TC32 独立构建
  `python tools\build_tc32_flight.py --define=-DC_YAW_BIAS_ALLOC_BENCH=1`
- text 39,864；data 408；bss 2,342；BIN 末 `0xDDA4`；应用区余 4,700 字节。
- bss 末 `0x841D96`；600 字节栈预留后空档 18 字节。实际栈和板上耗时待测。
- UART DMA 发送缓冲：诊断构建 `UART_DATA_LEN=152`；按字段上限估算 YBA 最坏
  约 142 字节，主机回归实测最大帧 89 字节。

## COM14 采集

```powershell
python tools\uart_sensor_monitor.py --yaw-bench --port COM14
```

CSV 默认写入仓库根目录 `data\logs\yaw_bench_年月日_时分秒.csv`。
同一份 CSV 用 `kind` 列区分 `YBS` 和 `YBA`，不适用字段留空。
工具兼容旧 16 字段 YBS / 24 字段 YBA，新字段对旧帧留空。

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
诊断帧均为 10 Hz 非阻塞发送；串口线上异步传输不阻塞控制。

### YBS（偏航零偏样本，19 字段）

```text
YBS,tick,seq,mode,phase,stable,setpoint,p0,p1,p2,p3,
    gz_raw,gz_q10,ytgt,temp_valid,temp,
    valid_n,gz_raw_mean,gz_q10_mean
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
| valid_n | 当前稳定窗口的有效样本数 |
| gz_raw_mean | 稳定窗口 Z 轴原始均值，LSB |
| gz_q10_mean | 稳定窗口扣偏后角速度均值，Q10 rad/s |

稳定窗口只在同一 setpoint 内累计，换档立即清零；`stable=0` 的过渡拍和
IMU 读取失败拍不计入 `valid_n` 和均值。

### YBA（分配/计时统计，29 字段）

```text
YBA,tick,seq,mode,phase,lim,srp,syaw,seg,win,
    amean,amax,tmean,tmax,uamax,samax,utmax,stmax,
    sat,satrun,s1,s2,udrop,miss,
    base_pwm,p0,p1,p2,p3
```

| 字段 | 单位/含义 |
|---|---|
| mode | 2=持续饱和性能 |
| phase | 1=已解锁记录，0=未记录或已冻结 |
| lim | 本拍 `MotorMixerOutput.limited` |
| srp/syaw | 实际保留比例，Q15 |
| seg | 0=全量，1=第一段，2=第二段 |
| win | 本窗口有效样本数（20 拍=100 ms） |
| amean/amax | 分配器耗时窗口均值/最大值，µs |
| tmean/tmax | 整拍耗时窗口均值/最大值，µs |
| uamax/samax | 未饱和/饱和分配器最大耗时，µs |
| utmax/stmax | 未饱和/饱和整拍最大耗时，µs |
| sat | 饱和拍累计 |
| satrun | 最长连续饱和拍数 |
| s1/s2 | 第一段/第二段实际使用拍数 |
| udrop | 诊断帧 UART 忙丢弃累计 |
| miss | 控制调度丢拍累计 |
| base_pwm | 当前基础 PWM（油门映射后） |
| p0..p3 | FlightSafety 之后四路实际 PWM |

`tmean/tmax` 从本拍 200 Hz 控制开始，计到本拍诊断组帧和非阻塞 UART
提交完成之后；只计 CPU 执行时间，不等待串口线上传输。当前帧回传上一窗口
已经完成的统计，本拍耗时进入下一窗口。

`sat/satrun/s1/s2` 和耗时最大/累计只统计模式 2 中**安全门处理后仍解锁**
的控制拍。解锁瞬间开始新一轮并保存 `miss` 起点；上锁瞬间冻结本轮结果，
后续 10 Hz 帧仍可读到最终汇总。重新解锁会清空上一轮统计，上锁期间的大耗时
和丢拍不会带入下一轮。诊断 UART 忙丢帧与控制调度丢拍分别计数；UART 忙时
控制继续，已经测得的累计最大值和计数保留。

## 验证状态

| 项目 | 状态 |
|---|---|
| 诊断关闭正式路径 | 通过。正式 IDE 重建 BIN 仍为 36,612 字节、SHA256 `1FA0AF9B...`，与交付一致；正式基线文件未改。 |
| 诊断全链回归 | 通过。上锁进入/锁定禁止切换、停桨/176/230/176、UART 忙控制继续、急停/失联清零、饱和模式走正式分配链。 |
| 整拍计时 | 通过。向诊断帧注入 20 µs，YBA 的 `tmax` 从 0 增至 20 µs，证明组帧/提交耗时计入整拍。 |
| UART 忙保留最大值 | 通过。忙期间诊断帧丢弃，恢复后 YBA 仍能读到含注入耗时的累计最大耗时。 |
| 上锁/再解锁隔离 | 通过。上锁期间制造大耗时和调度丢拍后重新解锁，新轮 `tmax=0`、`miss=0`。 |
| YBS/YBA 新字段 | 通过。YBS 换档边界、YBA 基础/四路实际 PWM、稳定窗口字段和旧帧兼容解析。 |
| 帧长度 | 通过。主机回归最大帧 89 字节，低于诊断 UART 152 字节缓冲；按字段上限估算最坏约 142 字节。 |
| TC32 构建 | 通过。BIN 40,356 字节，应用区余 4,700；bss 末 `0x841D96`，600 字节栈预留后空档 18；1 个既有 warning。 |
| 板测 | 待用户烧录 `0x4000` 后按上述顺序采集；板端分配器/整拍耗时、UART 丢帧和控制丢拍待实测。 |
