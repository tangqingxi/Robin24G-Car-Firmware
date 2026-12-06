# LPC2623 原始气压 UART 诊断（4 Hz / 8x OSR）

## 镜像

```text
firmware_delivery\history\baro_raw_uart\Robin_24G_Car_baro_raw_uart_4hz_osr8.bin
17508 字节
SHA256 C95498D3E4BE229588B66D13FD3D57D7CB1F92310170F483EEA1D688F20E178A
应用烧录地址 0x4000
应用区结束 0x4000 + 17508 = 0x8464（上限 0xF000，剩余 27548 字节）
```

## 构建

从仓库根目录执行：

```powershell
python tools\build_tc32_flight.py --define=-DC_BARO_RAW_UART_DIAG=1
```

本次实际生效的相关宏：

```text
-DC_FLIGHT_CONTROL_EN=1      # 来自 TC_PLATFORM_SDK_122X_cmake.json 的 Robin_24G_Car_Flash 目标
-DC_FLIGHT_BARO_EN=0         # 构建脚本默认值，本诊断不启用飞行气压测量
-DC_BARO_RAW_UART_DIAG=1     # 本次新增的独立台架诊断开关
```

`C_BARO_RAW_UART_DIAG` 在 `flight/FlightConfig.h` 中默认 0，日常飞行、遥控和
Bootloader 构建不定义它，行为不变。

镜像格式校验使用 `telink_b85m_platform_src1015/tools/tl_check_fw_tool/tl_check_fw2.exe`，
构建脚本已执行一次并输出 `output done!`。该工具会追加 16 字节校验/尾部信息，
重复执行会继续追加，因此交付 BIN 不再重复运行它。

## 采样路径

固件入口在 `User_main_loop_process()` 的最前面：`C_BARO_RAW_UART_DIAG=1` 时只调用
`BaroRawUart_Process()` 后返回，不进入 `FlightLoop_Process()`、遥控解码、姿态初始化、
高度估计或混控。`UserPwmPinInital()` 只把四路电机脚置低，PWM 外设不启动，电机保持停转。

传感器配置（真实驱动 `LPC2623_rateset()`）：

```text
PSR_CFG (0x06) = 0x23
  bit[6:4] = 010  -> 压力通道 4 Hz
  bit[2:0] = 011  -> 8 倍过采样
MEAS_CFG (0x08) = 0x05
  bit[2:0] = 101  -> 仅连续压力测量，不启用温度通道
```

读取流程：

1. `LPC2623_CheckId()` 只核对产品 ID，不读取校准系数；ID 失败 1 s 后重试。
2. 轮询 `MEAS_CFG` 的 bit4（`LPC2623_PRESSURE_READY`）。
3. 就绪后调用 `LPC2623_ReadRaw()`；该函数读取 `0x00..0x02` 三字节并返回有符号
   原始压力码，同时更新 `s32PresValue`。
4. 只有读取成功才取一次 `clock_time()` 作为 `tick`，`seq` 加一，然后组帧发送。
5. 读成功后至少等满一个 4 Hz 周期（250 ms）再检查下一次就绪；`PRS_RDY` 在压力
   结果被读取后由传感器清零，因此不会把同一次转换发两遍。
6. 未就绪或读取失败只跳过，不补零、不重发上一条样本；串口忙时本帧丢弃，但
   `seq` 已经递增，主机可以看到缺口。

采集不依赖温度补偿、气压零点、姿态或高度估计。

## UART 帧

```text
BR1,<tick>,<seq>,<raw_pressure>\n
```

- 115200 8N1，复用现有非阻塞 `UartTrySend()`；忙时丢帧，不等待。
- `tick`：成功读样时采到的板端 24 MHz 时钟，32 位无符号十进制。
- `seq`：每成功读到一条新样本递增一次，从 1 开始；即使该帧因串口忙未发出也递增。
- `raw_pressure`：`LPC2623_ReadRaw()` 返回的有符号原始压力码，十进制，可为负数或 0。
- 线路上只输出上述 BR1 行，没有初始化文本、温度、气压高度或调试统计。

## 上位机采集

从仓库根目录执行：

```powershell
python tools\uart_sensor_monitor.py --baro-raw --port COM12 --duration 60
```

默认 CSV 写到 `data/logs/baro_raw_年月日_时分秒.csv`，也可用 `--csv` 指定。
CSV 列：

```text
recv_s,recv_epoch,rel_s,tick,seq,raw_pressure,gap
```

- `recv_s`/`recv_epoch`：主机接收时间；
- `rel_s`：由 32 位板端 tick 展开得到的相对秒数（24 MHz，处理回绕）；
- `tick`、`seq`、`raw_pressure`：保留原始整数，不做温补或换算；
- `gap`：序号不连续或与上一条相对时间差超过 0.75 s 时置 1。

窗口只有一条滚动曲线：横轴为板端相对时间（秒），纵轴为原始压力计数。
只画实际收到的样本；`gap=1` 处插入 NaN 断线，不插值。`--no-plot` 只记录 CSV，
`--simulate` 可用内置模拟源自测（含 tick 回绕、零值、负值和一次缺口）。

## 已完成的验证

主机回归（`tools/regression/`）：

- `test_lpc2623_config.c`：直接编译真实 `PressSen_Lpc2623.c`，模拟 I2C 写入，
  断言 `LPC2623_rateset(PRESSURE_SENSOR, 4, 8)` 产生 `PSR_CFG=0x23`。
- `test_baro_raw_uart.c`：真实 `BaroRawUart.c` + 模拟传感器/时钟/串口，覆盖
  4 Hz/OSR8 配置调用、未就绪不发帧、读取失败不发帧且不占序号、成功读样才发帧、
  tick 取读样时刻、串口忙时序号仍递增、负数/零原样输出、32 位 tick 回绕。
- `test_baro_raw_monitor.py`：BR1 解析、串口分包重组、tick 回绕展开、CSV 字段与
  整数原始值、序号/时间缺口断线、无窗口绘图数据（NaN 断点、滚动 x 轴）。

构建与镜像：

- TC32 编译成功，`tl_check_fw2.exe` 输出 `output done!`；
- `python tools\check_bin_size.py` 通过：`0x4000+17508=0x8464 <= 0xF000`，剩余 27548 字节；
- 默认飞行构建在改动前后均为 24676 字节、SHA256
  `60E148A98CF31D481149F426EB22AE6AF3B99B84C7405123C1E08E15B5D2F8BB`，
  日常飞行基线未受影响。

本轮未烧录、未连接实机，也未验证真实传感器波形。
