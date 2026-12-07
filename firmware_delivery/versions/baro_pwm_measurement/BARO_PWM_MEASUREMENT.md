# 桨风压力测量固件

分支：`feat/baro-pwm-measurement`
基线：`f6b75bf`（机载飞控基线）
测量固件提交：3c44a1156a349cf7f07922ecd98fc72eaf9249b0
上位机/测试修复：215bf5ef2a82e55b873c21858bc917451f40ea45、2f4a1d99c123977d593a579aa64b972dbcf559aa、6166508a17506d87a9192fc1dfb1b1b241a718e6、e493776752759606671c458ee2bcf2ae145b1984（沿用上述固件产物）

本固件只做固定高度、带桨、多 PWM 档位的压力/PWM/温度数据采集。补偿表
拟合、补偿启用和补偿效果验证留到拿到新数据之后。

## 测量口径

- LPC2623 芯片温补后的压力直接计算 HB；不启用任何桨风补偿。
- 压力 64 Hz / OSR8，温度 1 Hz；气压取零、5 Hz 高度低通、130 点最小二乘
  垂速、手动油门和 K3 行为保持基线。
- 每个有效压力样本发送一条 PM 帧：
  - `sample_tick`：压力样本板端 tick；
  - `seq`：压力样本序号；
  - `p_01pa`：芯片温补压力，0.1 Pa；
  - `ctrl_tick`：消费该样本并锁存四路 PWM 的控制拍 tick；
  - `pwm0..3`：FlightSafety 之后的四路实际输出；
  - `hb/h/vz`：当前 HB、估计高度、估计垂速（mm、mm/s，向上为正）；
  - `age_us`：`ctrl_tick - sample_tick`，用于检查换档对齐误差；
  - `drop`：累计丢 PM 帧数；
  - `flags`：低 4 位 HB 状态，bit4 已解锁，bit5 温度 tick 有效；
  - `raw_temp`：LPC2623 原始温度计数（不是摄氏度）；
  - `temp_tick`：该温度样本的板端 tick。
- 温度 1 Hz 更新；`temp_tick` 可能早于 `sample_tick`，上位机可计算温度年龄。
- UART 非阻塞。PM 帧未发出时保留下一条并在后续控制拍重试；新样本到来
  仍未发出则旧帧作废并累计 `drop`，不阻塞 200 Hz 控制拍。

## 构建

```powershell
python tools\build_tc32_flight.py --define=-DC_BARO_PWM_MEASURE=1
```

默认 TC32 工程配置：飞控开启、气压开启、64 Hz/OSR8、温度 1 Hz/OSR1。
测量开关默认关闭；关闭时 PM 帧不发送，控制行为与基线一致。

## 镜像

```text
Robin_24G_Car_Flash.bin  35,044 字节
  SHA256 EDDFC5D24A03FA034569C57313B6AE18E7A81D679B9C2A34A8F9E5EE67F7A849
Robin_24G_Car_Flash.elf 164,656 字节
  SHA256 D440B5A6074127D93B5D71A18F65B488BAB516EE1CF31836E7515F17C81E10D9
Robin_24G_Car_Flash.map 224,190 字节
  SHA256 0162D2B561FD03B2489E18A553763C647DFE903D4647B9C4054DF946D52D311E
```

- 烧录地址：`0x4000`
- 应用区：text 34,556；data 408；bss 2,250；BIN 末 `0xC8E4`；
  `0x4000` 起剩余 10,012 字节。
- RAM：`_end_bss_ = 0x841D3A`；按链接脚本保留 600 字节栈后上限
  `0x841DA8`，余 110 字节。
- ELF 中已确认 `BaroPwmMeasure_OnSample`、`BaroPwmMeasure_Service`、
  `BaroVerticalEstimate_Step`、`VerticalControl_Update`。

## UART 帧与吞吐

- PM 帧典型 78 字节（主机模拟，真实量级）；温度/压力极值下仍小于
  160 字节，UART 缓冲按 160 字节配置。
- 设计目标约 64 条 PM/秒；典型 78 B × 64 ≈ 5.0 kB/s。
- B6 约 10 Hz、K6 约 5 Hz，合计典型约 1.2 kB/s。
- 115200 8N1 约 11.5 kB/s，典型总吞吐约 6.2 kB/s（约 54%）。
- 串口忙时 PM 丢帧在 `pm_drop` 中累计；实测帧率、温度更新率和丢帧率
  待板测。

## 采集

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14
```

默认保存到 `data\logs\baro_comp_<时间>.csv`；采集后移到
`data\experiments\baro_pwm_measurement\raw\` 并按轮次改名。需要直接写入
`raw/` 时可再加 `--csv data\experiments\baro_pwm_measurement\raw\baro_pwm_YYYYMMDD_HHMMSS_round01.csv`。

界面同一条板端时间轴显示：
- 四路实际 PWM 和均值；
- 气压高度 HB（m，向上为正）；
- 温补压力相对本轮起始停桨段的变化（Pa），仅显示，CSV 保留原始 `p_01pa`。

有逐压力样本 PM 数据时优先用 PM；没有 PM 时回退 B6/K6。K3 关闭时 PWM、
HB、压力照常显示。状态栏显示绝对压力、LPC2623 温度原始计数和年龄、
HB 零点就绪、PM 帧率和序号断点。K6 的估计高度/垂速和模式仍写入 CSV。

## 本次修复回归

- PM 重复回传：走真实 `FlightLoop_Process`，`BaroMeasure_GetSample` 在多个
  控制拍重复返回同一 seq/pressure_tick。串口畅通时 64 个新样本得到 64 条
  唯一 PM；重复 seq 不覆盖待发帧、不增加 `pm_drop`；帧保留首次锁存的 PWM
  和 tick。
- 串口忙：同一 seq 重现后恢复发送，`pm_drop` 保持 0；新样本替换尚未发出的
  旧帧时只计一次丢帧，替换帧的 `drop=1`。
- 相对压力基准：有 PM 时只用 PM 自己的板端样本时间和同源 PWM 判断起始
  停桨段；B6 先到或 PM 更晚到都不能提前定值或卡在“基准缺失”。锁存后
  缓存裁剪、窗口平移、再次回零和 B6/PM 混合都不改写基准；新一轮重新建立。
- 混合到达回归：B6 10 ms/PWM60 先到、PM 0 ms/PWM0/1000000、PM 15 ms/
  PWM60/1000165，基准 1000000，末点 16.5 Pa；PM 0/5/15 ms 与 B6 10 ms
  混合时，基准为停桨段中位数 1000050，末点 16.5 Pa。
- 串口忙回归：同一压力 seq 重试期间实际把油门从 100 改到 150/200，
  恢复发送后帧仍保留首次锁存的四路 PWM 和 ctrl_tick。
- 纯 B6 会话保留兼容：起始停桨段和首次升档确定基准，无 PM 时压力图回退 B6。
- 基准会话源：本轮收到有效 PM 后固定为 PM，B6 不再参与基准判定；B6 暂定后
  只允许切到 PM 一次。PM 锁定后，后续 PM/B6、再次停桨和缓存裁剪都不能改变。
- 最终状态提前返回：基准进入 locked/missing 后不再追加或排序候选；锁定后
  追加 2048 条 PM，候选列表仍为空，长采不会持续增加开销。
- 扩展混合回归：首次显示 16.5 Pa 后连续交错运行档 B6/PM 并逐次刷新，基准
  保持原 PM 值、PM 压力点仍为 16.5 Pa、状态栏无“基准缺失”、候选不增长。
- B6→PM 切换：B6 锁定后首条有效 PM 会清空旧 B6 的 `_p0_01pa`。首条 PM 为
  停桨样本时按 PM 暂定基准显示 0.0 Pa；首条 PM 已是运行档时提示“基准缺失”、
  相对压力曲线为空；后续运行档 PM 锁定到 PM 自己的停桨值并显示 16.5 Pa。
- 逐帧刷新回归：B6 在 0.000/0.300 s 停桨、0.510 s 升档锁定；两条用例在
  0.600 s 输入首条 PM（1000200），分别验证停桨首条和运行档首条。
- 完整 `tools/regression/run_key_regression.ps1` 通过；默认关闭构建无 PM
  发送符号，测量构建包含 `BaroPwmMeasure_*`。

## 烧录后短采检查

1. 烧录 `0x4000`，停桨静置，等 HB 零点就绪。
2. 升到低档（建议 60 PWM），再回 0；确认四路 PWM 随操作变化。
3. 确认压力和 HB 同步有数据，`temp_tick` 约每秒更新。
4. 保存完整 CSV，检查 PM 序号、`pm_drop`、`pm_age_us` 和实际压力帧率。

板测数据放到 `data/experiments/baro_pwm_measurement/raw/`，每轮一个
原始 CSV；字段、命名和轮次记录模板见同级 README。
