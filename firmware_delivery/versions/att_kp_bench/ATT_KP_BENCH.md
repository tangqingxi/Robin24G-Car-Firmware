# 姿态估计 Kp 在线对比固件（ATTK v2）

本版独立比较同一颗 IMU、同一拍数据下的三组 Mahony Kp：
**0.5 / 1.0 / 2.0**。Kp=0.5 组直接复用正式基线估计；另外两组从基线
初始化完成的同一姿态出发，只改变 Kp。三组滤波都按 200 Hz 更新，
20 Hz 非阻塞回传一条 ATTK v2 帧，台架测试时电机保持停转。


> 本目录是原停桨台架版（ATTK v2）历史交付，未随带桨版重建。
> TC32 上 Kp=1.0/2.0 的 32 位有界纠偏修正已在
> `versions/att_kp_bench_motor_on` 带桨台架版中交付；本目录 BIN 保持原样。

## 镜像

```text
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.bin
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.elf
firmware_delivery/versions/att_kp_bench/Robin_24G_Car_att_kp_bench.map
```

- 烧录地址：`0x4000`
- BIN：36,772 字节，SHA256 `A28431872CDE91C24D639E0A72AEE9ACDAE6E85548770B4DC99F586C07AB1DD0`
- ELF：167,577 字节，SHA256 `B6E2754F2FD0D2964E3CF4DE2AB949D522C1EC8B69D2C1ACDD87998BE56EAA66`
- map：214,102 字节，SHA256 `5CA3BE7637A6C34AA1F0C43ACB3D21CD2847AD653A94EAA778A50E36E5B4154F`
- 构建：

```text
python tools\build_tc32_flight.py --define=-DC_ATT_KP_BENCH=1 --define=-DC_FLIGHT_CONTROL_EN=1
```

- text 36,276；data 408；bss 2,334；BIN 末 `0xCFA4`；应用区余 8,284 字节。
- bss 末 `0x841D8E`；600 字节栈预留后空档 26 字节。
- UART 缓冲 96 字节；ATTK v2 帧固定 95 字节，可装入现有 DMA 缓冲。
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

界面同时显示加速度模长、样本/三组有效状态、跳拍、累计长间隔、UART
漏发和整拍最大耗时；无效组不会把旧姿态画成新点。

3. CSV 默认保存到 `data\logs\att_kp_*.csv`。每行并排保存三组四元数、
   roll/pitch（°）、实际 Kp、同拍加速度（mg/g）、陀螺（Q10/°/s）、
   机载 tick、完整 32 位 dt（µs）、有效位、跳拍、长间隔计数、UART
   漏发和整拍最大耗时。
4. 关闭窗口即停止采集、保存 CSV 并释放 COM14；`--no-plot` 只写 CSV。

## 一轮短测试

- 静置几秒：比较三组 roll/pitch 的静止波动。
- 做一次已知角度的倾斜并停住：比较三组回稳速度；Kp 越大回稳越快，
  但静止噪声通常也更大。
- 回中：观察三组回中过程。
- 做一次姿态尽量保持不变的短距离平移：比较加速度扰动引起的假倾角，
  Kp 越大越容易被短时加速度拉偏。

## 断采恢复

相邻有效 IMU 样本间隔超过 100 ms 时：

- 三组都跳过本拍积分，保留各自四元数；
- Kp=0.5 基线按自身规则清除上一拍陀螺积分端点（`have_prev=0`）；
- Kp=1.0/2.0 两组同步清除端点；
- 下一拍恢复时，三组都只用当前角速度作为首个积分端点，不会把断采前的
  旧角速度再平均进来；
- 长间隔计入累计计数，即使断采发生在两个 20 Hz 回传帧之间也能在日志
  和界面看到。

## ATTK v2 帧

95 字节小端二进制：

```text
[0..3]   'A','T','K',0x02
[4..7]   u32 tick（IMU 样本时间戳，24 MHz）
[8..11]  u32 dt_us（实际采样间隔，解决 65535 µs 回绕）
[12]     u8 valid（bit0..2 三组，bit3 本拍 IMU 样本有效）
[13..18] s16 acc_mg[3]
[19..24] s16 gyro_q10[3]
[25..72] s32 q[3][4]（Q15，w/x/y/z）
[73..84] s32 kp_q15[3]（16384/32768/65536）
[85..86] u16 skip（调度跳拍）
[87..88] u16 uart_drop
[89..90] u16 tick_max_us
[91..92] u16 seq
[93..94] u16 long_gaps（累计长间隔次数）
```

监视器同时兼容旧版 `ATK,0x01` 91 字节帧；旧帧的 dt 为 16 位，长间隔计数
补 0。

## Kp=2.0 定点说明

`FLIGHT_ATT_KP_BENCH_2_Q15=65536` 超过 s16/Q15 的 32768 表示范围，必须
用 32 位保存。`Euler_UpdateKp()` 在乘满可信度或满叉积误差时使用 64 位
中间量和 64 位舍入移位，避免 32 位溢出、截断或被夹到 1.0。回归中
Kp=0.5/1.0/2.0 的纠偏量约为 81/163/326，最后一组确实按 2.0 运行。

## 验证

- `PASS attitude Kp: q2(0.5/1.0/2.0)=81/163/326, Kp2=65536`。
- `PASS attitude Kp bench v2: frames=27 kp=16384/32768/65536 gap=2/2 drop=2`。
- 断采 120 ms 时三组有效位清零、四元数逐位保留、端点清除；恢复首拍
  只有加速度纠偏的小变化；UART/CSV 的 `dt_us=120000`、`long_gaps=1`。
- 断采发生在两帧之间时，下一帧累计计数为 2。
- 0.5 组与正式基线估计逐位一致；初始化、IMU 无效、UART 忙和跳拍通过。
- 监视器 v1/v2 解析回归和样例窗口/CSV 通过。
- 正式基线未改：正式 IDE BIN 仍为 `21EAB0A3...`，TC32 BIN 仍为 `AAF62ABA...`。
- 板上实际噪声、回稳和假倾角对比由用户采集。
