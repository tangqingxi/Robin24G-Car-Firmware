# 固件清单

本清单是人工阅读版；机器可读的路径、字节数和 SHA256 以
[manifest.json](manifest.json) 为准。入口见 [README.md](README.md)。

## 当前唯一机载飞控基线

| 项目 | 值 |
|---|---|
| 文件 | `versions/flight_baseline/Robin_24G_Car_Flash.bin` |
| 同次构建 | `Robin_24G_Car_Flash.elf`、`Robin_24G_Car_Flash.map` |
| 说明 | [FLIGHT_BASELINE.md](versions/flight_baseline/FLIGHT_BASELINE.md) |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1`；线性补偿和姿态遥测为基线固定行为，无额外开关 |
| 字节数 | BIN 35,316 / ELF 165,100 / map 151,364 |
| SHA256 | BIN `CB9E6E344BDF5B945E1631B0CC900D00273B9F7D99F0F8CD1F8BAF67EA8A3FE6`；ELF `F23871C327917F8667F2F23E730AADCE99BDB9D0C12DD4EC3469E2BB98E874B0`；map `D8BA76FB9FDFE302F5199A3E669E72FA5E397A7CA56235DAA01CC5FB18D0C97D` |
| 烧录地址 | `0x4000` |
| 反馈链 | 64 Hz 温补压力 → FlightSafety 实际 PWM → 线性补偿（0.062 × PWM 均值 Pa）→ BaroHb 零点/HB → BaroVerticalEstimate（200 Hz 拍 5 Hz 高度低通 + 130 点最小二乘垂速）→ VerticalControl |
| 控制参数 | 中位死区 30；位置 P=0.15 s⁻¹；离中满杆上升 0.50 m/s、下降 0.25 m/s；共用垂速 P=3、I=0.10 s⁻²；积分约 4g 状态、a_cmd 2g；修正 1/拍、交回 4/拍、输出 ±1000；中位目标垂速不受杆量限幅 |
| 调参入口 | `flight/FlightTuning.h` 的“垂向估计与控制（唯一飞控链路）”区块；截止频率按 Hz 填写，构建自动生成 Q16 |
| 遥测 | B6 的 `p_01pa` 保留芯片温补原始压力，HB 回传补偿后值，另含时间戳和四路 PWM；K6 输出闭环高度、垂速、目标垂速、修正、请求油门、限幅标志和四路 PWM；ATT 以 10 Hz 输出 Q15 姿态四元数；K6 离中 0x40 可与其它限幅标志组合 |
| 主机回归 | 通过：130 点就绪门槛、升降符号、中位输出不受杆量限幅、回中重锁、气压失效交回、失联/急停清零、B6/K6 混合 CSV 和界面数据源 |
| 线性补偿回归 | 通过：0/60/190/330 PWM 为 0/37/118/205 计数，四路 60/190/330/0 为 90 计数；HB 修正方向、重复样本不重复扣补偿、原始压力保留，补偿后 HB 进入高度/垂速估计链 |
| 姿态遥测回归 | 通过：就绪前不发 ATT，UART 忙时不丢帧，解锁后 100 ms 节奏，tick 回绕正确 |
| IDE 构建 | 通过：IoT Studio `Robin_24G_Car_Flash` Clean + Build，0 error；6 个 warning 均来自既有驱动。改参普通 Build 已验证能更新固件 |
| TC32 独立构建 | 通过：无参数 `python tools\build_tc32_flight.py` 构建；ELF 含 `BaroPwmLinearComp_Counts`、`BaroPwmLinearComp_Apply`、`BaroVerticalEstimate_Step`、`VerticalControl_Update` 和 `AttitudeTelemetry_Service`；BIN 35,316 字节，应用区余 9,740；bss 末 `0x841D02`，600 字节栈后余 166；SHA256 `A1759A9B5A8741EC7988FB66633E78A1018D956C06EB579438CFC5E3F009DE86`；与 IDE BIN 因链接路径/对象顺序不同而字节不同 |
| 应用区 | text 34,828；data 408；bss 2,190；BIN 末 `0xC9F4`；`0x4000` 起应用区剩余 9,740 字节 |
| RAM | `_end_bss_ = 0x841CFE`；链接脚本按 600 字节栈预留，上限 `0x841DA8`，余 170 字节 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证 |

## 辅助固件

| 用途 | 文件 | 适用设备 | 烧录地址 | 字节 | SHA256 |
|---|---|---|---|---:|---|
| 无 OTA bootloader | `auxiliary/Robin_24G_Bootloader_no_ota.bin` | Robin_24G Car 主板 | `0x0` | 6844 | `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096` |
| 遥控器恢复 | `auxiliary/Robin_24G_Remote_logkey.bin` | Robin_24G 遥控器 | `0x0` | 19880 | `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09` |
| 六轴校准维护 | `auxiliary/Robin_24G_Car_maint_269a.bin` | Robin_24G Car 主板 | `0x4000` | 17716 | `F8E59BD29D35C2D8138F9CE60D5202C32907DFB50C7B469EFF60DF123B5C5C38` |

六轴维护镜像使用 `-DC_MAINT_269A_EN=1`，默认输出 `0x269A` 二进制六轴帧，
约 100 Hz；校准脚本见 `manifest.json` 和 `tools/README.md`。

## 历史与归档

- 旧飞控版本和旧高度链路已从 `versions/` 活动目录移除，可按 Git 历史追溯。
- [archive/](archive/) 保存清理前 K3 5 Hz/130 点构建和已退役 BLS 诊断件，
  不进入当前入口。
- [history/INDEX.md](history/INDEX.md)：旧 K3 纯 P、旧 AutoAlt、退役 4 Hz
  原始气压诊断和 `README_DETAIL.md` 的现存路径与 Git 恢复方法。
- [archive/](archive/) 还保留更早的飞行、400 Hz、姿态、地面气压诊断镜像；
  逐项字节数和 SHA256 见 `manifest.json` 的 `archive` 数组。
- `../firmware_baseline/`：出厂原始镜像，保持原路径。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

校验覆盖当前 baseline 的 BIN/ELF/map、辅助固件、历史镜像、归档镜像、
原始基线和本机 IDE 烧录目录副本。历史恢复件如不在当前树，先按
`history/INDEX.md` 或 `manifest.json` 的 `source_note` 恢复，再核对。
