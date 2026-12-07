# 桨风压力补偿试验固件

分支：`feat/baro-pwm-compensation`
基线：main 上的 `flight_baseline`（BIN 34,036 字节，SHA `E54145F2...`）。

## 开关与接入点

- `FlightTuning.h`：`C_BARO_PWM_COMP`，默认 0（基线行为）；试验固件用
  `-DC_BARO_PWM_COMP=1` 构建。
- 接入点：芯片温补之后、气压取零和 HB 换算之前。取零和运行时使用同一
  补偿后压力口径。
- 补偿压力 = 芯片温补压力 − 分段线性表估计的桨风压力偏差。
- 第一版 PWM 取四路实际输出平均值；表和开关都在 `FlightTuning.h`。

## 拟合数据

使用固定高度带桨多 PWM 档位日志：

```text
拟合：data/logs/baro_comp_20261207_132307.csv
      data/logs/baro_comp_20261207_133439.csv
      data/logs/baro_comp_20261207_133010.csv
独立验证：data/logs/baro_comp_20261206_204024.csv
```

`205055/205727` 的 190 PWM 压力偏差接近 0，按无桨/单档参考处理，不参与
拟合。PM 日志没有温度列，因此没有增加温度项。

## 拟合表

表项为 `{四路平均 PWM, 压力偏差 0.1 Pa}`；偏差为正表示电机使压力读数
升高。0.1 Pa 约对应 8.5 mm HB。

```text
PWM    0 ->   0
PWM   60 ->  42  (约 357 mm)
PWM  140 -> 126  (约 1071 mm)
PWM  190 -> 165  (约 1402 mm)
PWM  330 -> 218  (约 1853 mm)
```

`FlightTuning.h` 中填写的是四舍五入后的整数：

```c
#define C_BARO_PWM_COMP_TABLE \
    { {0u, 0}, {60u, 42}, {140u, 126}, {190u, 165}, {330u, 218} }
```

## 独立验证

验证轮 `baro_comp_20261206_204024.csv`：

- 190 PWM：补偿前 HB 偏移约 933–1394 mm；补偿后残差约 -466 至 -4 mm。
- 60 PWM：补偿前 HB 偏移约 -118 至 411 mm；补偿后残差约 -474 至 55 mm。
  60 档位样本分散，首版表按拟合中位数取 42，验证出现一定过补偿。
- 换档假垂速：按当前 5 Hz 高度低通 + 130 点最小二乘离线回放，
  最大峰值由 2.954 m/s 降到 1.428 m/s，约降低 52%。
- 330 PWM 只有一轮拟合数据，没有独立验证；需后续补一轮重复。

## 构建与镜像

构建命令：

```powershell
python tools\build_tc32_flight.py --define=-DC_BARO_PWM_COMP=1
```

同目录文件：

```text
Robin_24G_Car_Flash.bin  34,164 字节  SHA256 2E83F3491C7EDFC0E8442F852AA5D6695BCC8E52E2ED5FCB8E10C6BE8F0DCC82
Robin_24G_Car_Flash.elf 163,242 字节  SHA256 71AA295B3F72F8F02BAF735CF010EB4D3B2B28CEFB143881D53B0A378E8CE421
Robin_24G_Car_Flash.map 221,794 字节  SHA256 93C8664465739C5130BBA1D71B01168938AA94445F1EA4F94947F07E155BAF81
```

- 烧录地址：`0x4000`
- 应用区：BIN 末 `0xC574`，`0x4000` 起剩余 10,892 字节。
- RAM：bss 2,154；`_end_bss_ = 0x841CDA`；600 字节栈预留后余 206 字节。
- ELF 中已确认 `BaroPwmComp_Apply`、`BaroVerticalEstimate_Step`、
  `VerticalControl_Update`。

## 回归与分析工具

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
python tools\analyze_baro_pwm_comp.py
```

关键回归已覆盖补偿关闭/开启、表插值、端点保持、BaroHb 取零后 HB 变化，
以及原有机载飞控链路。分析工具可复现上表的拟合与验证结果；本目录
`ANALYSIS_REPORT.json` 保存了本次拟合和独立验证的完整明细。

## 板测

烧录 `0x4000` 后由用户完成固定高度多 PWM 档位、换档和手动抬放验证。
重点比较补偿前后的 HB 偏移、K6 垂速峰值和换档瞬态；60 PWM 与 330 PWM
需要更多重复轮次确认。
