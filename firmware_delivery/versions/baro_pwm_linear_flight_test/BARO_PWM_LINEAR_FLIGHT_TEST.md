# 桨风线性压力补偿试飞固件

分支：`feat/baro-pwm-measurement`
基线：`f6b75bf`
测量固件提交：`3c44a1156a349cf7f07922ecd98fc72eaf9249b0`
试飞补偿提交：9e7fc176400eddae524d53f012c803d5ec3ffd9f

本固件把 7 轮新数据拟合出的线性 PWM 压力补偿接入高度估计，同时开启 PM
测量遥测。补偿公式和测量只用于上板试验，控制参数保持基线。

## 补偿公式与接入

- 输入：`FlightSafety` 之后的四路实际 PWM 平均值。
- 公式：`ΔP = 0.062 × PWM 平均值`，单位 Pa。
- 修正压力 = LPC2623 芯片温补压力 − ΔP。
- PWM 为零时补偿为零。
- 定点：压力统一用 0.1 Pa；四路 PWM 和为 `sum` 时，
  补偿计数 = `(sum × 31 + 100) / 200`，四舍五入，中间值用 32 位。
  60/190/330 PWM 分别扣约 3.7/11.8/20.5 Pa。
- 现有数据覆盖 0–330 PWM；高于 330 的补偿值属于线性外推。
- 接入点：气压取零和 HB 换算之前；取零与运行时使用同一压力口径。
- 修正后的 HB 进入原有 5 Hz 高度低通和 130 点最小二乘垂速估计；
  垂速 PI、K3 和其他控制参数不变。
- 四路 PWM 快照与 PM 遥测共用，每个新压力样本只应用一次；重复样本
  不会累加补偿。

## 开关

```text
C_BARO_PWM_LINEAR_COMP   默认 0；试飞 BIN 显式开启
C_BARO_PWM_MEASURE       试飞 BIN 同时开启
```

## 遥测口径

- PM/B6 的 `p_01pa` 保留扣除桨风前的 LPC2623 芯片温补压力。
- PM/B6 的 HB 为补偿后的值。
- PM 保留与补偿对应的四路实际 PWM、压力样本 tick/序号、控制拍 tick、
  `age_us`、温度原始计数/tick 和丢帧计数。
- K6 保留估计高度、垂速、目标垂速、修正和 K3 模式。
- 同一份试飞日志可用同一 PWM/原始压力离线重算补偿关、开两种情况。

## 构建

```powershell
python tools\build_tc32_flight.py --define=-DC_BARO_PWM_LINEAR_COMP=1 --define=-DC_BARO_PWM_MEASURE=1
```

默认关闭版：

```powershell
python tools\build_tc32_flight.py
```

## 镜像

```text
Robin_24G_Car_Flash.bin  35,108 字节
  SHA256 C6C2597F17C76A48CBAAE1D9D0AB8EF6384D8221D9EEAEDD9DD8D59E86E5EA20
Robin_24G_Car_Flash.elf 164,869 字节
  SHA256 E60954B624FE61B45800DBC31E121F6846BB2AF61F78F7844183248A15EDD048
Robin_24G_Car_Flash.map 225,672 字节
  SHA256 AC567A2D990AD2A3E0BBA4E787A282F6C9C6862A772683573E4C36BE28C39D89
```

- 烧录地址：`0x4000`
- 应用区：text 34,616；data 408；bss 2,250；BIN 末 `0xC924`；
  `0x4000` 起剩余 9,948 字节。
- RAM：`_end_bss_ = 0x841D3A`；600 字节栈预留后上限 `0x841DA8`，
  余 110 字节。
- ELF 已确认 `BaroPwmLinearComp_Apply`、`BaroPwmMeasure_OnSample`、
  `BaroVerticalEstimate_Step`、`VerticalControl_Update`。

默认关闭版 BIN 34,036 字节，SHA `87342E901ED5CDFBE223EB579F8CEBCC9415B7829A2DD828C002C5C02CEC78A7`；
ELF 无 `BaroPwmMeasure_*` / `BaroPwmLinearComp_*` 符号，行为保持基线。

## 采集

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14
```

默认保存到 `data\logs\baro_comp_<时间>.csv`；试飞后移到
`data\experiments\baro_pwm_measurement\raw\` 并按轮次改名。需要直接写入
`raw/` 时可加 `--csv`。

## 回归

- 补偿关闭：HB 和估计保持原压力口径。
- PWM 为零：补偿为零。
- 60/190/330 PWM：补偿计数 37/118/205（3.7/11.8/20.5 Pa）。
- 四路 PWM 不相等：按四路和 `sum × 31 / 200` 计算。
- HB 修正方向：补偿后压力降低，HB 向上为正。
- 重复样本：同一 seq/pressure_tick 不会重复扣补偿。
- 原始压力：`BaroHb_GetPressure01Pa` 和 PM `p_01pa` 保留未补偿值。
- 补偿后的 HB 进入 5 Hz 高度低通和 130 点垂速估计。
- 完整 `tools/regression/run_key_regression.ps1` 通过；默认关闭版无
  PM/线性补偿符号，试飞版两个模块均存在。

## 试飞前短采

1. 烧录 `0x4000`，停桨静置，等 HB 零点就绪。
2. 升到低档，再回停桨；确认 PM 连续、四路 PWM 随操作变化。
3. 确认 PM/B6 的 `p_01pa` 仍是原始温补压力，HB 随 PWM 变化而补偿。
4. 保存完整 CSV，检查 PM 丢帧、温度和 PWM/HB 时间对齐。

用户负责烧录和飞行采集；板上帧率、丢帧和温度更新以实测为准。
