# 小飞机 α–β 高度估计台架固件

本镜像用于小飞机 α–β 高度估计的 A/B 台架对照。算法来源和调参依据见仓库根目录
`state_estimation_cuav_port.md`；所有手动调参集中在：

```text
telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight\FlightTuning.h
```

`FlightConfig.h` 只负责引入该头文件并保留构建/诊断开关。日常飞行默认组与高度实验组
分开，避免把台架的 32 点置零带进日常构建；气压通道本身统一 4 Hz/OSR8。

## 当前镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation.bin

30916 字节
SHA256 431D99C83A593E6C915EE4AE2E4739B2A6B9BBD3833BE98FF56BAFEB3841F933
应用烧录地址 0x4000
应用区结束 0x4000 + 30916 = 0xB8C4（上限 0xF000，剩余 14140 字节）
静态 RAM：retention 348 + data 12 + bss 1966 = 2326 字节（不含栈）
```

该镜像为 **4 Hz A** 组：α=0.12、β=0.003、Ki=0.002、τ_out=3.0 s。
这组值是本机台架起调值，尚未按本机已知高差的升降数据整定；本轮只交付 A 组。
同条件 B 组用同一份源码重新编译：

```text
4 Hz B：α=0.30、β=0.008、Ki=0.005、τ_out=2.5 s
```

## 整组配置

`FlightTuning.h` 用 `FLIGHT_TUNING_GROUP` 选择整组：

| 组 | 宏值 | 气压 | 置零 | α | β | Ki | τ_out |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 日常飞行 | 0（默认） | 4 Hz | 8 点 | 0.20 | 0.010 | 0.002 | 5.7 s |
| 4 Hz A | 1 | 4 Hz | 32 点 | 0.12 | 0.003 | 0.002 | 3.0 s |
| 4 Hz B | 2 | 4 Hz | 32 点 | 0.30 | 0.008 | 0.005 | 2.5 s |

日常组只用于保持原飞行构建；α–β 不参与飞控，日常飞行仍走现有 TwoStage。
压力通道统一 4 Hz、8 倍过采样；温度统一 1 Hz、1 倍过采样。A/B 只对照估计器参数，
采样配置完全相同。飞控气压测量与高度 UART 台架都从 `FlightTuning.h` 读取同一组采样值。

本次实际生效：

```text
C_FLIGHT_CONTROL_EN=1              # 构建脚本默认
C_FLIGHT_BARO_EN=0
C_HEIGHT_EST_UART_DIAG=1
FLIGHT_TUNING_GROUP=1
C_BARO_SAMPLE_HZ=4                 # 小飞机统一压力 4 Hz
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
BARO_ALT_ZERO_SAMPLES=32
C_AB_ALPHA_Q16=7864                # 0.12
C_AB_BETA_Q16=197                  # 0.003006
C_AB_KI_Q16=131                    # 0.001999
C_AB_OUTPUT_TAU_MS=3000
C_AB_AZ_SCALE_Q16=65536            # 新算法 1.0 倍
```

### 构建命令

A 组（本镜像）：

```powershell
python tools\build_tc32_flight.py --define=-DFLIGHT_TUNING_GROUP=1 --define=-DC_HEIGHT_EST_UART_DIAG=1
```

B 组（同条件对照时重新构建并烧录）：

```powershell
python tools\build_tc32_flight.py --define=-DFLIGHT_TUNING_GROUP=2 --define=-DC_HEIGHT_EST_UART_DIAG=1
```

日常飞行构建不带这两个宏，保持原行为；本次改动前后默认镜像均为
24676 字节、SHA256 `029DB291B58F2324FC64BFB8DEAD05F40945D7D5E53F7E33087E3E9062D15829`。
默认构建仍为 24676 字节；目录搬迁改变了对象链接顺序，镜像哈希随之变化，源码功能差异仅为
压力通道统一到 4 Hz/OSR8。
B 组只做编译校验，不写入交付路径；其编译结果为 30916 字节、SHA256
`8BD3C0E8C3B32A433CA8E51A05D42A1A2FC7974A43051EBD186C336FA8E66F5A`。

## 采样与估计

```text
IMU/控制调度：200 Hz
压力：4 Hz，8 倍过采样
温度：1 Hz，1 倍过采样
温度平均：关闭
可选气压低通：C_BARO_LPF_EN=0，本轮关闭
```

α–β 模块：`flight/estimation/AlphaBetaAlt.c/.h`，可独立主机测试。
`flight/diagnostics/HeightEstUart.c` 只负责采样、调用和遥测。本诊断不再运行
旧 TwoStage/BV 对照；`TwoStage.c` 和 `K3Baro.c` 仍保留给其他诊断/对照构建。

### 零点与固定零偏

- 连续静止时累计 **32 个有效压力样本**建立气压零点；未采满就移动时清空窗口，
  重新静止后从 0 开始。置零期间原始压力/温度照常记录。
- 固定 AZ 零偏：姿态就绪后连续静止至少 **5 s** 且至少 **100 个有效 IMU 点**，
  取平均得到 `b_fixed`；中途移动或 IMU 无效则重新累计。
- 两项都就绪后，用当次 HB 初始化 `h_fused`、`h_out`，垂速置零。

### 每拍顺序

```text
a       = AZ_raw·1.0 - b_fixed - b_online
v_pred  = vz + a·dt_imu
dh      = (vz + v_pred)/2 · dt_imu
h_pred  = h_fused + dh

h_out  += dh
h_out  += (1 - exp(-dt_imu/τ_out))·(h_pred - h_out)
vz      = v_pred        # 每个有效 IMU 拍写回，下一拍继续积分
h_fused = h_pred

新有效 HB：
r        = HB - h_pred
h_fused  = h_pred + α·r
vz       = v_pred + β·r/dt_baro
b_online = clamp(b_online - Ki·r·dt_baro, -0.02, +0.02)
```

实现要点：

- 全部用定点：高度/垂速/加速度 Q16，HB 为毫米，时间用 24 MHz tick；
- `dt_imu`、`dt_baro` 都取实际相邻样本 tick 差，不假定 5 ms/250 ms；
- `τ_out=0` 时 `h_out` 始终等于 `h_fused`：IMU 拍后等于 `h_pred`，气压校正后
  立即同步为新的 `h_fused`；`τ_out>0` 时沿用上面的输出跟踪顺序；
- `Ki=0` 时在线零偏清零；
- 输出跟踪系数用 `(1-exp(-x)) ≈ x/(1+x/2)` 定点实现，主机测试用浮点
  `1-exp(-dt/tau)` 核对；
- 新算法 AZ 用 1.0 倍；本诊断不再运行旧 TwoStage/BV 对照；
- 本诊断不再维护 8 点 HB 队列、不再计算气压斜率 `v_baro`，BI 里该字段
  保留位置但置 0，并用 flags bit7 标记“未提供”。

### 异常处理

- 重复序号/相同 tick/时间倒序：丢弃，不融合，计 duplicate；
- 正常传输延迟（now 晚于 sample tick，但未超过 2.5 s）：按 sample tick 融合；
- 气压 2.5 s 未更新：标为过期，暂停预测，BH/BI 的 expired 位置 1；
- 过期恢复：沿用已建立零点，`h_fused`/`h_out` 对齐新 HB，垂速清零；
- IMU 步长超过 100 ms：跳过本拍预测，标 IMU gap；
- 32 位 tick 回绕：所有差值用 u32，主机测试覆盖多次回绕。

## UART 帧

115200 8N1，复用非阻塞 `UartTrySend()`。BP/BA/BS/BT 保持旧格式；BV 只保留旧日志解析，
新增 BH/BI 输出 α–β 状态；旧固件 BC1 仍可解析。所有帧共用板端 24 MHz tick。

每 5 ms 拍最多启动一帧，忙时保留 pending 下一拍再发。BH/BI 查询
`AlphaBetaAlt_Get` 使用本拍采样完成后的板端时钟，避免 IMU 样本 tick
晚于本拍起点时被无符号差值误判为过期。

### 原有帧（保持兼容）

```text
BP,tick_hex,seq,raw,temp,temp_tick_hex,comp_01pa,fixed_mm,rt_mm,valid
BA,tick,seq,qw,qx,qy,qz,ax,ay,az,valid
BV,tick,seq,az_pred_q16,h_mm,vz_mm_s,valid
BS,tick,seq,zero_n,zero_ready,imu_ready,bias_ready,cal_valid,az_n,hb_n,over5ms,missed,tx_drop
BT,tick,seq,imu_max_us,baro_max_us,fusion_max_us,uart_max_us,full_max_us
```

- BP 每个实际压力样本一条，`fixed_mm`/`rt_mm` 是旧 BaroAltitude 的固定参考温度、
  实时温补高度，板上向上为负；`valid` 位含义保持原样。
- BV 是旧固件的 TwoStage 对照帧；本诊断不再发送 BV，但上位机仍可解析旧日志里的 BV。
- BA 四元数 Q15，原始加速度为 T-3488 计数（传感器原坐标）。

### BH：α–β 高度（约 10 Hz）

```text
BH,tick_hex,seq,hb_mm,h_fused_mm,h_out_mm,vz_mm_s,flags
```

- `hb_mm`：α–β 自己的气压高度，向下为正；
- `h_fused_mm`：内部融合高度，向下为正；
- `h_out_mm`：输出跟踪高度，向下为正；
- `vz_mm_s`：融合垂速，向下为正；
- `flags`：
  - bit0 当前有效
  - bit1 32 点零点已建立
  - bit2 固定 AZ 零偏已建立
  - bit3 已有 HB
  - bit4 气压过期
  - bit5 估计器已初始化
  - bit6 IMU 长间隔
  - bit7 仅 BI 使用：`v_baro` 未提供

### BI：α–β 辅助量（约 10 Hz）

```text
BI,tick_hex,seq,hb_tick_hex,v_baro_mm_s,b_online_q16,residual_mm,dt_baro_ms,flags
```

- `v_baro_mm_s`：本诊断不再提供，固定为 0；BI flags bit7 置 1 表示未提供；
- `b_online_q16`：在线零偏，Q16 m/s²，限幅 ±0.02；
- `residual_mm`：本次 HB 残差；
- `dt_baro_ms`：相邻融合气压样本的实际间隔；
- `flags` 同 BH。

BH 和 BI 同一快照使用相同 tick/seq，CSV 可按 tick/seq 对齐；HB 修改在
BP 样本上，BH 以 10 Hz 重发最近值。

## 上位机

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM12 --duration 600
```

- 检测到 BH/BI 时：上图只画 HB / h_fused / h_out，下图只画融合垂速 vz；
  不再画 v_baro；
- 旧 BP/BV/BI 日志仍可解析；只有旧 BP/BV 时仍按旧模式画三条高度和融合垂速；
- 只有 BC1 时：退回原始压力/温补压力双图；
- 显示时向上为正；CSV 保留板端原始符号（向下为正）；
- 只画实际样本，缺帧或无效处断线，不做平滑、拟合或插值；
- CSV 以 `kind` 区分 BP/BA/BV/BH/BI/BS/BT/BC1，新增
  `hb_tick,hb_mm,h_fused_mm,h_out_mm,v_baro_mm_s,b_online_q16,residual_mm,dt_baro_ms,ab_flags`。

## 台架实验建议

1. 烧录 A 组，平放静止，等到 BH 的 zero/bias/ready 位都置 1。
2. 静置约 30 s，抬高约 0.5 m 保持约 20 s，放回静置约 25 s，再做连续升降，
   最后静置约 25 s。
3. 同一动作复测 A、B；比较放回后前 5 s 高度偏移、末段垂速和连续升降跟踪。
4. 需要单独看气压低通时，把 `C_BARO_LPF_EN` 改为 1 另做一轮，不改变 A/B 主对照。

## 已完成验证

- `test_alpha_beta_alt.c`：32 点零点、运动中重开、5 s/100 点零偏、α/β 正负方向、
  实际 `dt_baro`、在线零偏方向和限幅、Ki=0、tau_out=0、重复/过期/恢复、
  32 位 tick 回绕；连续 20 个有效 IMU 拍、恒定 +1 m/s² 核对 Δv≈0.10 m/s、
  Δh≈0.005 m 及随后 HB 校正；并用浮点参考核对输出跟踪系数和 β 积分量纲。
- `test_height_est_uart.c` 额外模拟 IMU 样本比本拍起点晚 2 ms、气压 ready
  保持到读走的真实顺序：旧查询时间会复现 BH/BI valid=0，修复后初始化完成
  BH/BI valid=1，停止气压 3 s 后仍正确置过期位。
- `test_height_est_uart.c`：真实 HeightEstUart + BaroFixed + BaroAltitude +
  AlphaBetaAlt，覆盖 32 点置零、BP 固定/实时高度、BH/BI 帧长极值、
  采样后查询时钟、串口忙丢帧和压力序号缺口。
- `test_height_est_monitor.py`：BP/BA/BV/BH/BI/BS/BT 解析、联合 CSV、缺帧/无效
  断线、HB/h_fused/h_out、仅 vz 的实时图、旧 BI 字段读取、600 s 多次 tick 回绕。
- 关键回归（除当前 HEAD 既有 `ground_diag` 用例外）通过；默认飞行镜像
  24676 字节/SHA `029DB291...`。目录搬迁改变链接顺序，尺寸不变；源码审计
  未发现默认功能的代码差异。
- TC32 A/B 组均编译成功；A 组 `tl_check_fw2.exe` 输出 `output done!`，
  `check_bin_size.py` 通过（0x4000+30916=0xB8C4 <= 0xF000）。

板端实际耗时、漏拍和串口丢帧需烧录后由 BS/BT 记录确认；本轮未烧录、未连接实机。
