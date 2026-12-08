# 姿态估计 Kp 在线对比固件（ATTK）

本版独立比较同一颗 IMU、同一拍数据下的三组 Mahony Kp：
**0.5 / 1.0 / 2.0**。Kp=0.5 组直接复用正式基线估计；另外两组从基线
初始化完成的同一姿态出发，只改变 Kp。三组滤波都按 200 Hz 更新，
20 Hz 非阻塞回传一条 ATTK 帧，台架测试时电机保持停转。

## 镜像

```text
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.bin
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.elf
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.map
```

- 烧录地址：`0x4000`
- BIN：36,692 字节，SHA256 `775007B8479FF79A4AE26FA895572AA915989F9F48318626BB05C42B419FFFF2`
- ELF：167,453 字节，SHA256 `9754DF16A84F583138E71BB23EDFCBB56F0FC4CF5F3EB1ED5382C4DB5F6A66F4`
- map：216,840 字节，SHA256 `E77C777A251DA502DFC4938D16FB458948B2562578E487D6CC4FF3098103666C`
- 构建：

```text
python tools\build_tc32_flight.py --define=-DC_ATT_KP_BENCH=1 --define=-DC_FLIGHT_CONTROL_EN=1
```

- text 36,200；data 408；bss 2,326；BIN 末 `0xCF54`；应用区余 8,364 字节。
- bss 末 `0x841D86`；600 字节栈预留后空档 34 字节。
- UART 缓冲 96 字节；ATTK 帧固定 91 字节。
- 1 个既有编译 warning。

## 操作

1. 上电后保持机身固定，等待静止初始化完成（约 500 ms）；三组自动运行，
   不需要解锁，电机始终保持停转。
2. 打开实时窗口：

```powershell
python tools\uart_sensor_monitor.py --att-kp --port COM14
```

默认打开 roll、pitch 两张图，三条曲线固定为：

| 组 | Kp | 颜色/标签 |
|---|---:|---|
| 0 | 0.5 | 蓝色 `Kp=0.5` |
| 1 | 1.0 | 绿色 `Kp=1.0` |
| 2 | 2.0 | 红色 `Kp=2.0` |

界面同时显示加速度模长、样本/三组有效状态、跳拍、UART 漏发和整拍最大
耗时；无效组不会把旧姿态画成新点。

3. CSV 默认保存到 `data\logs\att_kp_*.csv`。每行并排保存三组四元数、
   roll/pitch（°）、实际 Kp、同拍加速度（mg/g）、陀螺（Q10/°/s）、
   机载 tick、dt（µs）、有效位、跳拍、UART 漏发和整拍最大耗时。
4. 关闭窗口即停止采集、保存 CSV 并释放 COM14；`--no-plot` 只写 CSV。

## 一轮短测试

- 静置几秒：比较三组 roll/pitch 的静止波动。
- 做一次已知角度的倾斜并停住：比较三组回稳速度；Kp 越大回稳越快，
  但静止噪声通常也更大。
- 回中：观察三组回中过程。
- 做一次姿态尽量保持不变的短距离平移：比较加速度扰动引起的假倾角，
  Kp 越大越容易被短时加速度拉偏。

## ATTK 帧

91 字节小端二进制：

```text
[0..3]   'A','T','K',0x01
[4..7]   u32 tick（IMU 样本时间戳，24 MHz）
[8..9]   u16 dt_us（实际采样间隔）
[10]     u8 valid（bit0..2 三组，bit3 本拍 IMU 样本有效）
[11..16] s16 acc_mg[3]
[17..22] s16 gyro_q10[3]
[23..70] s32 q[3][4]（Q15，w/x/y/z）
[71..82] s32 kp_q15[3]（16384/32768/65536）
[83..84] u16 skip（调度跳拍）
[85..86] u16 uart_drop
[87..88] u16 tick_max_us
[89..90] u16 seq
```

三组更新都使用同一组 `acc_mg`、`gyro_q10`、`tick` 和实际 dt；20 Hz 只是
显示/导出，三组内部仍按 200 Hz 推进。

## Kp=2.0 定点说明

`FLIGHT_ATT_KP_BENCH_2_Q15=65536` 超过 s16/Q15 的 32768 表示范围，必须
用 32 位保存。`Euler_UpdateKp()` 在乘满可信度（32768）或满叉积误差
（32768）时使用 64 位中间量和 64 位舍入移位，避免 32 位溢出、截断或
被夹到 1.0。回归中 Kp=0.5/1.0/2.0 的纠偏量约为 81/163/326，最后一组
确实按 2.0（4 倍）运行。

## 验证

- `PASS attitude Kp: q2(0.5/1.0/2.0)=81/163/326, Kp2=65536`。
- `PASS attitude Kp bench: frames=21 kp=16384/32768/65536 skip=3 drop=2`。
- 0.5 组与正式基线估计逐位一致；初始化、IMU 无效、UART 忙和跳拍计数通过。
- ATTK 解析回归通过（含 30° roll 回算）。
- 样例数据实际打开窗口并保存 CSV；三条曲线来自同一帧的同一组输入。
- 正式基线未改：正式 IDE BIN 仍为 `21EAB0A3...`，TC32 BIN 仍为 `AAF62ABA...`。
- 板上实际噪声、回稳和假倾角对比由用户采集。
