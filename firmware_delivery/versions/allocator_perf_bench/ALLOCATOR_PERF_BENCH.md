# 饱和性能测量固件（YBA）

本版只做一件事：上电等待解锁，解锁后直接运行正式控制链，用遥控杆触发
饱和。不使用微调键，也不跑自动油门档。界面显示基础/实际 PWM、退让段、
分配器和整拍耗时，并分别统计整拍 >5 ms、错过计划截止、调度跳过和
UART 漏帧。

## 镜像

```text
firmware_delivery/versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.bin
firmware_delivery/versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.elf
firmware_delivery/versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.map
```

- 烧录地址：`0x4000`
- BIN：39,044 字节，SHA256 `0592B67DFC2C8CE422C95ECD8E378F988903B4AC75201F2B0366FA349FDBDF57`
- ELF：138,941 字节，SHA256 `157E1E8285C92032DA56E5CD14330822ADABF6E6F82594C326C7CAF875AA9D22`
- map：229,008 字节，SHA256 `787E638743D9B4537B716F824FDC4D8DFB8EE4A97A1174AFEF085050FD7682C8`
- 构建：`python tools\build_tc32_flight.py --define=-DC_ALLOC_PERF_BENCH=1`
- text 38,544；data 408；bss 2,346；BIN 末 `0xD884`；应用区余 6,012 字节。
- bss 末 `0x841D9A`；600 字节栈预留后空档 14 字节。
- UART 缓冲 164 字节；YBA 按字段上限约 156 字节，主机回归实测最大 103 字节。
- 1 个既有编译 warning。

## 操作

1. 上电后保持上锁，低杆解锁后直接走正式控制链。
2. 用遥控杆组合打 roll/pitch/yaw，在高低基础油门下制造持续饱和。
3. 窗口命令：

```powershell
python tools\uart_sensor_monitor.py --allocator-perf --port COM14
```

默认打开实时窗口并同步保存 CSV，CSV 在 `data\logs\allocator_perf_*.csv`。
关闭窗口即停止采集、保存 CSV 并释放串口；`--no-plot` 才走纯终端。

## 界面与帧

界面显示：

- 基础 PWM、四路实际 PWM、当前退让段、s_rp/s_yaw；
- 分配器耗时和整拍耗时（均值/最大值），第一条曲线带 5 ms 红色参考线；
- 第一段、第二段累计拍数柱状图和文字；
- 整拍 >5 ms、错过计划截止、调度跳过、UART 漏帧四个独立计数。

YBA 帧（31 字段，10 Hz 非阻塞）：

```text
YBA,tick,seq,mode,phase,lim,srp,syaw,seg,win,
    amean,amax,tmean,tmax,uamax,samax,utmax,stmax,
    sat,satrun,s1,s2,udrop,miss,
    base_pwm,p0,p1,p2,p3,over5,deadline
```

| 字段 | 含义 |
|---|---|
| base_pwm | 当前基础 PWM |
| p0..p3 | FlightSafety 之后四路实际 PWM |
| seg | 0 全量，1 第一段，2 第二段 |
| srp/syaw | 实际保留比例 Q15 |
| amean/amax | 分配器耗时窗口均值/最大，µs |
| tmean/tmax | 整拍耗时窗口均值/最大，µs |
| sat/satrun/s1/s2 | 饱和拍、最长连续饱和、第一/第二段累计拍 |
| udrop | 诊断帧 UART 忙丢弃 |
| miss | 控制调度跳过拍 |
| over5 | 整拍超过 5 ms 的拍数 |
| deadline | 结束时刻超过下一拍计划截止的拍数 |

整拍耗时从本拍 200 Hz 控制开始，计到本拍诊断组帧和非阻塞 UART 提交
完成之后；当前帧回传上一窗口已经完成的统计。统计只覆盖模式 2 中安全门
处理后仍解锁的拍，解锁开始新一轮、上锁冻结本轮；重新解锁清空上一轮。
UART 忙时控制继续，已测得的累计最大值和计数保留。工具兼容旧的
24/29 字段 YBA，新字段对旧帧留空。

## 验证

- 关键回归通过：开机等待、解锁后走正式分配链、基础/实际 PWM、退让段
  1/2 累计、整拍计时包含组帧（注入 5001 µs 后 `tmax` 和 `>5 ms` 计数
  增加）、UART 忙后累计最大值保留、上锁大耗时/丢拍不污染下一轮、
  急停/失联清零。
- 样例数据实际打开窗口：确认基础/实际 PWM、5 ms 线、第一/第二段累计
  和 CSV 保存可见。
- 正式基线未改：正式 IDE BIN 仍为 36,612 字节、SHA256 `1FA0AF9B...`。
- 板上实际耗时和丢拍由用户采集。
