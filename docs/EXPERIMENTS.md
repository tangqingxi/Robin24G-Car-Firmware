# 实验索引

本索引把最近的板测原始记录、分析图和结论放在一起。`data/` 已在
`.gitignore` 中忽略，**原始数据和图片不会随 Git 同步**；本文件记录路径
和 SHA256，便于在本机长期核对。后续实验统一放在
`data/experiments/日期_实验名/`，原始数据放 `raw/`，分析结果放
`analysis/`。

COM14 采集仍按原流程保存到 `data/logs/baro_comp_<时间>.csv`；采集完成后
再按实验名移入 `data/experiments/`。现有启动命令和保存流程不变。

## 1. 2026-12-05 64 Hz 纯气压抬放

- **条件**：固定机身，64 Hz 温补压力、8 s 静置零点；约 73.5 cm
  地面↔桌面抬放；约 111.5–123.3 s 和 134.8–145.0 s 两次电机转动。
- **固件**：原始 B6 来自旧 `firmware_delivery/versions/baro64_est_diag/`
  （64 Hz 纯诊断，高度 τ=500 ms；该包已从活动目录移除，可按 Git 历史
  恢复）；回放分析使用 K3 候选估计器（高度 τ=3000 ms、
  垂速 τ=2000 ms，见 `docs/HANDOFF_BARO64.md`）。
- **原始数据**：
  `data/experiments/20261205_baro64_lift/raw/baro_comp_20261205_230831.csv`
  （172 s，1679 条 B6、171 条 BR；SHA256
  `94A0FE4018AC0DA83A717DADE27F5F0A15B34C14029DCED850B3DC403EA7549A`）。
- **分析结果**：
  - `analysis/baro64_k3_3s_replay.csv`（3 s 回放逐样本，SHA256
    `3BA217EEBE2CA9C4E82FF689FE060FBD827486455D92DF33D401F9E66918E3D0`）
  - `analysis/baro64_k3_3s_replay.png`（滤波高度/垂速，SHA256
    `6421647D91D77D75319EB27501792F333F5EB02C984AAB3E3D07372FFABE5852`）
- **结论**：实际有效采样约 62.07 Hz，最大气压间隔 29 ms，最长控制拍
  4.447 ms，最小余量 206 µs，`over5=0`、`missed=0`。两次电机启动没有
  方向一致的气压高度跳变。桌面抬放/放下的 63% 响应约 3.5–4.5 s，
  与 3 s 高度低通加人手动作时间一致；停稳后垂速回到零附近，3 s 高度
  低通仍保留少量缓慢漂移。详见 `docs/HANDOFF_BARO64.md`。

## 2. 2026-12-04 十分钟静置（两级互补 + α–β）

- **条件**：无桨静置约 600 s，板端记录相对时间。
- **固件**：两级互补/α–β 高度实验镜像（历史诊断；源码和 BIN 见
  `firmware_delivery/archive/height_diag_20261205/` 或 Git 历史，
  具体版本号待补证）。
- **原始数据**：
  `data/experiments/20261204_baro_static_10min/raw/baro_comp_20261204_195903.csv`
  （600 s；SHA256
  `535180E518CD57FA5C1DFD7C931951A911820EBCCB7683E0EAA0EFC773BBF35C`）。
- **分析结果**：
  `analysis/height_experiment_20261204_195903.png`
  （SHA256 `981CBB963995E020BB957C7BEFF649F546C32CE283D28EB9D22D9B2553809BB2`）。
- **结论**：图注记录 BP 2353 条（4 Hz）、BV 6000 条（10 Hz）、
  BA 6000 条，置零 32/32；最长整拍 6291 µs，`over5=2329`、
  `missed=17`。固定参考温度气压高度随时间温度漂移明显；实时温补/
  融合曲线更接近实际上下移动，但十分钟静置仍有可见漂移和垂速噪声。

## 3. 2026-12-05 十分钟静置（α–β A 组）

- **条件**：无桨静置约 600 s，α–β A 组参数。
- **固件**：α–β A 组高度/垂速诊断镜像（历史；`FLIGHT_TUNING_GROUP=1`，
  见 `firmware_delivery/archive/height_diag_20261205/`，具体版本号待补证）。
- **原始数据**：
  `data/experiments/20261205_baro_static_10min/raw/baro_comp_20261205_182949.csv`
  （603 s；SHA256
  `479E99F2C0FE7CAC6B640D5F40F2D85F36E92F2F0BE5019FA1D053D63D003136`）。
- **分析结果**：
  `analysis/ab_group_a_20261205_182949_hb_out_vz.png`
  （SHA256 `12847ECA8696A2CF33169810740DFD9310C0211336A02DC435B8E7F29FE3A6A1`）。
- **结论**：HB、内部 h_fused 和输出 h_out 在十分钟内缓慢漂移约
  0.4–0.5 m；融合垂速基本在 ±0.03 m/s 内，偶有 0.03–0.04 m/s
  峰值。该组用于对照 A 组静态漂移和垂速噪声。

## 4. 2026-12-05 桌面振动（无桨怠速）

- **条件**：无桨怠速，分别手持、桌面自由和桌面加重物；按电机启动
  相对时间对齐。
- **固件**：Z 轴/MotorDiag 振动诊断镜像（历史；见
  `firmware_delivery/archive/height_diag_20261205/Z_AXIS_DIAG.md`，
  具体版本号待补证）。
- **原始数据**：
  `data/experiments/20261205_desk_vibration/raw/baro_comp_20261205_210322.csv`
  （239 s；SHA256
  `66AE5CC20CA4616F20CD7E7844564D9CF82792DD42BB83A89C08E54EE8CEEDB3`）。
- **分析结果**：
  `analysis/z_axis_20261205_210322_hand_vs_desk.png`
  （SHA256 `945957CFED77B46B9AD4137964B4F74F2781E385553CBFEE9A35CA9D4CCA1757`）。
- **结论**：同样是无桨怠速，桌面加重物/桌上自由条件的原始 Z 均值
  变化为 +207/+170/+300 mg；手持条件为
  −117/−142/−71/−140/−220 mg，方向相反。桌面和手持不能直接混比，
  后续振动对比必须固定安装方式。

## 5. 2026-12-04 CUAV/PX4 气压对照

- **条件**：同一高度附近静置，PX4 `sensor_baro` 1 Hz 与本机 4 Hz
  温补气压对照；各自减去均值后比较波动。
- **固件**：本机 4 Hz 温补气压采集镜像（历史；版本号待补证）。
  PX4 参考来自 QGroundControl ULog。
- **原始数据**：
  - `raw/baro_comp_20261204_183229.csv`（本机，656 s；SHA256
    `D3477B036D13D26C019057DB70225448243C5C29556B75CB1EC232B42C769572`）
  - `raw/log_87_2026-12-4-19-43-12.ulg`（PX4/QGC ULog 副本，SHA256
    `4DB3C5027E7B54818B76F2E31D794328D4EA72976A02FED0049EE63B3B0FB2AA`）
  - ULog 原件仍在
    `C:\Users\32450\Documents\QGroundControl\Logs\log_87_2026-12-4-19-43-12.ulg`，
    副本哈希与原件一致。
- **分析结果**：
  - `analysis/px4_vs_ours_baro_20261204_183229.png`（SHA256
    `4B4380D74C69E57D06F5F45B6B68D5EC7A467FF771297DCDF5F7D4881C4FFC97`）
  - `analysis/px4_sensor_baro_vs_vehicle_air_data.png`（SHA256
    `59CA546F92725665FF0B6AD46D24FC595754BFE93E6F755DA417B964DB0F3189`）
- **结论**：PX4 604 个样本/604 s，σ=5.03 Pa；本机 2587 个样本/
  656.08 s，σ=3.45 Pa。两条曲线减去均值后波动量级相近；均值差
  −219.4 Pa，可能是传感器/参考高度差异。ULog 与本机 CSV 的绝对
  时间对齐仍需补证，量化高度误差前应先统一零点和时间轴。

## 6. 2026-12-06 64 Hz 纯气压抬放（最新）

- **条件**：固定机身，64 Hz 温补压力、8 s 静置零点；约 73.5 cm
  地面↔桌面抬放；原始 CSV 159 s，B6 1514 条、BR 158 条。
- **固件**：原始 B6 来自旧 `firmware_delivery/versions/baro64_est_diag/`
  （64 Hz 纯诊断，高度 τ=500 ms；该包已从活动目录移除，可按 Git 历史
  恢复）；回放分析使用 K3 候选估计器（高度 τ=3000 ms、垂速 τ=2000 ms）。
- **原始数据**：
  `data/experiments/20261206_baro64_lift/raw/baro_comp_20261206_140530.csv`
  （SHA256
  `592ED3EBDAAEE19EE3E369AD266374862ED672BA9084BCE757A310EA909D6FBF`）。
  原文件在 `data/logs/baro_comp_20261206_140530.csv`，已移入本实验
  `raw/` 目录。
- **分析结果**：
  - `analysis/baro64_k3_3s_replay.csv`（3 s 回放逐样本，SHA256
    `748244C53B43455B88802400B25D301BA9C15C9CA08C510D168B5F3577810FDC`）
  - `analysis/baro64_k3_3s_replay.png`（滤波高度/垂速，SHA256
    `97B0AF4AE864AE3DF4AAC990107921D288D0D1C16A58F52D1B476EBAFE46763D`）
  - `analysis/replay_report.txt`（事件和停稳窗口文本，SHA256
    `037FFB2BCD2E386BA06EDDD422939FB5699045EAFA9A137471DB4A53FA171232`）
- **结论**：回放有效估计 1435 条，覆盖 155 s。69 s 和 123 s 的主要
  抬放/放下事件 63% 响应分别约 3.08 s 和 4.11 s，与 3 s 高度低通
  加人手动作时间一致；36 s/51 s 的小动作受压力噪声和事件判据影响，
  只作量级参考。原始数据在本机归档，Git 只跟踪本索引。

## 7. 2026-12-06 CUAV 十分钟静置

- **条件**：CUAV/PX4 十分钟静置 ULog；记录含
  `vehicle_air_data`、`vehicle_local_position`、`vehicle_attitude`、
  `sensor_combined`。
- **固件/来源**：CUAV/PX4 参考数据，不是本机飞控固件。
- **原始数据**：
  `data/experiments/20261206_cuav_static_10min/raw/log_101_2026-12-6-16-10-30.ulg`
  （SHA256
  `472F12FDDAF19543B828950350B9E2659AA6A1ADC8E3DFD0C88F236C3C9D88A7`）。
  ULog 原件仍在
  `D:\app\Wechat\Users\Documents\xwechat_files\wxid_p943u39vp4o422_85be\msg\file\2026-12\log_101_2026-12-6-16-10-30.ulg`，
  副本哈希与原件一致。
- **分析结果**：十分钟气压对照沿用现有的、已去掉飞控输出高度的
  气压对照图
  `data/experiments/20261204_cuav_compare/analysis/px4_vs_ours_baro_20261204_183229.png`
  （SHA256 `4B4380D74C69E57D06F5F45B6B68D5EC7A467FF771297DCDF5F7D4881C4FFC97`）；
  PX4 内部参考图
  `px4_sensor_baro_vs_vehicle_air_data.png`
  （SHA256 `59CA546F92725665FF0B6AD46D24FC595754BFE93E6F755DA417B964DB0F3189`）
  一并保留。
- **结论**：现有对照图显示 PX4 与本机 4 Hz 温补气压的波动量级相近
  （σ≈5.03 vs 3.45 Pa），均值差约 −219 Pa，可能是传感器/参考高度
  差异。`log_101` 是新的 CUAV/PX4 十分钟原始记录，专用重绘图和
  与本机 CSV 的绝对时间对齐待补。

## 8. 2026-12-05 CUAV 桌面振动

- **条件**：CUAV/PX4 桌面振动 ULog；记录含
  `vehicle_air_data`、`vehicle_local_position`、`vehicle_attitude`、
  `sensor_combined`。
- **固件/来源**：CUAV/PX4 参考数据，不是本机飞控固件。
- **原始数据**：
  `data/experiments/20261205_cuav_desk_vibration/raw/log_99_2026-12-5-16-36-12.ulg`
  （SHA256
  `2BEC18420429260218200B72B32E9734E39E9F599875B5B62F26597FC2DF3572`）。
  ULog 原件仍在
  `D:\app\Wechat\Users\Documents\xwechat_files\wxid_p943u39vp4o422_85be\msg\file\2026-12\log_99_2026-12-5-16-36-12.ulg`，
  副本哈希与原件一致。
- **分析结果**：现有同类桌面振动图
  `data/experiments/20261205_desk_vibration/analysis/z_axis_20261205_210322_hand_vs_desk.png`
  （SHA256 `945957CFED77B46B9AD4137964B4F74F2781E385553CBFEE9A35CA9D4CCA1757`）
  已挂到本索引。
- **结论**：现有同类图显示桌面加重物/桌上自由与手持条件的 Z 轴均值
  变化方向相反（桌面约 +170…+300 mg，手持约 −71…−220 mg），说明
  安装方式/支承条件会改变振动偏置。`log_99` 的 CUAV 专用重绘图和
  结论待补。

## 长期保留数据与哈希

以下文件位于本机 `data/experiments/`，**不进入 Git**；本表用于迁移
或磁盘核对。原始 CSV/PNG/ULog 已按原样保留。

| 实验 | 文件 | SHA256 |
|---|---|---|
| 64 Hz 抬放 | `raw/baro_comp_20261205_230831.csv` | `94A0FE40...EA7549A` |
| 64 Hz 抬放 | `analysis/baro64_k3_3s_replay.csv` | `3BA217EE...6918E3D0` |
| 64 Hz 抬放 | `analysis/baro64_k3_3s_replay.png` | `6421647D...BE5852` |
| 12-04 十分钟静置 | `raw/baro_comp_20261204_195903.csv` | `535180E5...BBF35C` |
| 12-04 十分钟静置 | `analysis/height_experiment_20261204_195903.png` | `981CBB96...09BB2` |
| 12-05 十分钟静置 | `raw/baro_comp_20261205_182949.csv` | `479E99F2...D003136` |
| 12-05 十分钟静置 | `analysis/ab_group_a_20261205_182949_hb_out_vz.png` | `12847ECA...FE3A6A1` |
| 桌面振动 | `raw/baro_comp_20261205_210322.csv` | `66AE5CC2...E8CEEDB3` |
| 桌面振动 | `analysis/z_axis_20261205_210322_hand_vs_desk.png` | `945957CF...4CCA1757` |
| CUAV 对照 | `raw/baro_comp_20261204_183229.csv` | `D3477B03...2C769572` |
| CUAV 对照 | `raw/log_87_2026-12-4-19-43-12.ulg` | `4DB3C502...B0FB2AA` |
| CUAV 对照 | `analysis/px4_vs_ours_baro_20261204_183229.png` | `4B4380D7...8C4FFC97` |
| CUAV 对照 | `analysis/px4_sensor_baro_vs_vehicle_air_data.png` | `59CA546F...DB0F3189` |

### 2026-12-06 新增归档

| 实验 | 文件 | SHA256 |
|---|---|---|
| 12-06 64 Hz 抬放 | `20261206_baro64_lift/raw/baro_comp_20261206_140530.csv` | `592ED3EBDAAEE19EE3E369AD266374862ED672BA9084BCE757A310EA909D6FBF` |
| 12-06 64 Hz 抬放 | `20261206_baro64_lift/analysis/baro64_k3_3s_replay.csv` | `748244C53B43455B88802400B25D301BA9C15C9CA08C510D168B5F3577810FDC` |
| 12-06 64 Hz 抬放 | `20261206_baro64_lift/analysis/baro64_k3_3s_replay.png` | `97B0AF4AE864AE3DF4AAC990107921D288D0D1C16A58F52D1B476EBAFE46763D` |
| 12-06 64 Hz 抬放 | `20261206_baro64_lift/analysis/replay_report.txt` | `037FFB2BCD2E386BA06EDDD422939FB5699045EAFA9A137471DB4A53FA171232` |
| CUAV 十分钟静置 | `20261206_cuav_static_10min/raw/log_101_2026-12-6-16-10-30.ulg` | `472F12FDDAF19543B828950350B9E2659AA6A1ADC8E3DFD0C88F236C3C9D88A7` |
| CUAV 桌面振动 | `20261205_cuav_desk_vibration/raw/log_99_2026-12-5-16-36-12.ulg` | `2BEC18420429260218200B72B32E9734E39E9F599875B5B62F26597FC2DF3572` |

两个 ULog 的微信原件路径已在第 7、8 节记录；副本哈希与原件一致。
ULog 专用分析图尚未重绘，索引中挂的是现有同类图。

完整 SHA256 可用：

```powershell
Get-FileHash data\experiments\*\raw\* -Algorithm SHA256
Get-FileHash data\experiments\*\analysis\* -Algorithm SHA256
```

## 仍需补证

- 12-04/12-05 两组十分钟静置和桌面振动使用的历史诊断固件版本号；
  当前只能从图注、源码目录和归档说明对应到诊断类型。
- 12-06 `log_101` 十分钟静置和 12-05 `log_99` 桌面振动目前只归档了
  ULog 原件/副本；索引中挂的是现有同类图，ULog 专用重绘图和结论
  待补。
- CUAV ULog 与本机 CSV 的绝对时间对齐；需要同一段静置的时间戳
  才能做严格的同高度误差量化。
- 11-25/11-30 的早期 CUAV ULog 尚未纳入本索引；对应实验如果继续
  使用，应按同一目录规范补登记。
