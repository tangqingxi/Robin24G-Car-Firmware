# 偏航零偏测量固件（YBS）

本版只做一件事：机身固定、油门低位、姿态杆回中后，用原有低杆解锁动作
启动一次自动档位 `0 → 176 → 0 → 230 → 0 → 176 → 0`，采集 Z 轴陀螺
并在上位机显示。不使用微调键循环选模式，不写入新的零偏补偿。

## 镜像

```text
firmware_delivery/versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.bin
firmware_delivery/versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.elf
firmware_delivery/versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.map
```

- 烧录地址：`0x4000`
- BIN：36,612 字节，SHA256 `AA2A474CCD9B5E503724B96491FE03EDAF400BDC96C4430D86E71A0470E474FA`
- ELF：168,207 字节，SHA256 `B9CC1748F0B75B237760FC34BB1D19681C56904E5B1763C7421CA6985265F610`
- map：223,138 字节，SHA256 `07D1B5DF16A35D2816C7C3DF17A0D18348966CB76CBA4BEAAB850C4B7343C7BB`
- 构建：`python tools\build_tc32_flight.py --define=-DC_YAW_BIAS_BENCH=1`
- text 36,112；data 408；bss 2,290；BIN 末 `0xCF04`；应用区余 8,444 字节。
- bss 末 `0x841D62`；600 字节栈预留后空档 70 字节。
- UART 缓冲 152 字节；YBS 按字段上限约 120 字节，主机回归实测最大 75 字节。
- 1 个既有编译 warning。

## 操作

1. 上电后保持上锁；机身固定、油门低位、姿态杆回中。
2. 用原有低杆解锁动作启动一次自动档位；随后不要再打姿态杆。
3. 窗口命令：

```powershell
python tools\uart_sensor_monitor.py --yaw-bias --port COM14
```

默认打开实时窗口并同步保存 CSV，CSV 在 `data\logs\yaw_bias_*.csv`。
关闭窗口即停止采集、保存 CSV 并释放串口；`--no-plot` 才走纯终端。

4. 一轮完成后停桨并显示“完成”。重新解锁会重新跑一轮；中途急停或失联
   会显示“未跑完（中断）”。

## 界面与帧

界面显示：

- 上锁/已解锁、当前档位、四路实际 PWM、是否稳定采样；
- Z 轴角速度（°/s，由扣固定零偏后的 Q10 rad/s 换算）；
- 稳定窗口有效样本数、Z 轴原始均值和扣偏均值；
- 运行状态：等待解锁（未启动）/运行中/完成/未跑完（中断）；
- 缺档位：缺档时直接列出缺失的档位名称；只收到停桨数据时不会显示完成。

YBS 帧（24 字段，10 Hz 非阻塞）：

```text
YBS,tick,seq,mode,phase,stable,setpoint,p0,p1,p2,p3,
    gz_raw,gz_q10,ytgt,temp_valid,temp,
    valid_n,gz_raw_mean,gz_q10_mean,
    run_state,step,step_total,step_mask,missing_mask
```

| 字段 | 含义 |
|---|---|
| phase | 当前步骤 0..6 |
| setpoint | 当前命令的四路等 PWM |
| p0..p3 | FlightSafety 之后四路实际 PWM |
| gz_raw/gz_q10 | Z 轴原始 LSB / 扣偏后 Q10 rad/s |
| valid_n | 当前档位稳定窗口有效样本数 |
| gz_raw_mean/gz_q10_mean | 稳定窗口 Z 轴原始/扣偏均值 |
| run_state | 0 等待解锁，1 运行中，2 完成，3 中断 |
| step | 当前步骤；step_total 固定 7 |
| step_mask | 已取得稳定有效样本的步骤位掩码 |
| missing_mask | 完成/中断时缺失的步骤位掩码 |

稳定窗口只在同一档位内累计，换档清零；过渡拍和 IMU 读取失败拍不计入。
工具兼容旧的 16/19 字段 YBS，新字段对旧帧留空。

## 验证

- 关键回归通过：开机等待、解锁启动、0/176/0/230/0/176/0 实际 PWM、
  完整一轮 step_mask=0x7F、急停中断缺档、重新解锁重跑、失联清零、
  UART 忙时控制继续。
- 样例数据实际打开窗口：确认等待解锁、运行中、完成、缺档和 CSV 保存可见。
- 正式基线未改：正式 IDE BIN 仍为 36,612 字节、SHA256 `1FA0AF9B...`。
- 板上实际耗时/丢帧待用户采集。
