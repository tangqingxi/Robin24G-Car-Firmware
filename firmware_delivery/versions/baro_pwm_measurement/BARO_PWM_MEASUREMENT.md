# 桨风压力测量固件

分支：`feat/baro-pwm-measurement`
基线：`f6b75bf`（机载飞控基线）
测量提交：d15cfaa7144550d5793f8258ad1cdb1a624c77db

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
Robin_24G_Car_Flash.bin  34,916 字节
  SHA256 B5489459DEB956268E4DD0D8A0F2989E073A69FD5962E3AF4D2EA176293253E5
Robin_24G_Car_Flash.elf 164,432 字节
  SHA256 B20B24EE2CAA81349F65814AE0F4B0A367DA6767AF5AEC9A88AD912EBEEE4C65
Robin_24G_Car_Flash.map 223,608 字节
  SHA256 6BF20A5B061DC56372816D6FB31650FC6C272E69935163850160EA4B645081BC
```

- 烧录地址：`0x4000`
- 应用区：text 34,428；data 408；bss 2,238；BIN 末 `0xC864`；
  `0x4000` 起剩余 10,140 字节。
- RAM：`_end_bss_ = 0x841D2E`；按链接脚本保留 600 字节栈后上限
  `0x841DA8`，余 122 字节。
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
python tools\uart_sensor_monitor.py --baro-comp --port COM14 --csv data\experiments\baro_pwm_measurement\raw\baro_pwm_YYYYMMDD_HHMMSS_round01.csv
```

界面同一条板端时间轴显示：
- 四路实际 PWM 和均值；
- 气压高度 HB（m，向上为正）；
- 温补压力相对本轮起始停桨段的变化（Pa），仅显示，CSV 保留原始 `p_01pa`。

有逐压力样本 PM 数据时优先用 PM；没有 PM 时回退 B6/K6。K3 关闭时 PWM、
HB、压力照常显示。状态栏显示绝对压力、LPC2623 温度原始计数和年龄、
HB 零点就绪、PM 帧率和序号断点。K6 的估计高度/垂速和模式仍写入 CSV。

## 烧录后短采检查

1. 烧录 `0x4000`，停桨静置，等 HB 零点就绪。
2. 升到低档（建议 60 PWM），再回 0；确认四路 PWM 随操作变化。
3. 确认压力和 HB 同步有数据，`temp_tick` 约每秒更新。
4. 保存完整 CSV，检查 PM 序号、`pm_drop`、`pm_age_us` 和实际压力帧率。

板测数据放到 `data/experiments/baro_pwm_measurement/raw/`，每轮一个
原始 CSV；字段、命名和轮次记录模板见同级 README。
