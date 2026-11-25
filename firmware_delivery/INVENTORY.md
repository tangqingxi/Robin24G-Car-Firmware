# BIN 清单

## 唯一日常飞行镜像

| 文件 | 用途 | 字节 | SHA256 | 烧录地址 |
|---|---|---:|---|---|
| `firmware_delivery/Robin_24G_Car_flight_control_baseline.bin` | 唯一现行飞行基线 | 24516 | `C4DE867D9C8C0B0937382EABF50DAFD307FD43BDA2994A98DE43473FEAAB07F2` | 0x4000 |

源码基准：

```text
29215e9988de9ed1ca9b13e34805a31c864c54e1
29215e9 更新定点诊断回归期望值
```

原路径：

```text
firmware_delivery/candidates/Robin_24G_Car_flight_control_baseline.bin
```

## 日常辅助固件

| 文件 | 用途 | 字节 | SHA256 | 地址 |
|---|---|---:|---|---|
| `firmware_delivery/candidates/Robin_24G_Bootloader_no_ota.bin` | 无 OTA bootloader | 6844 | `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096` | 0x0 |
| `firmware_delivery/candidates/Robin_24G_Remote_logkey.bin` | 遥控器恢复镜像 | 19880 | `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09` | 0x0 |
| `firmware_delivery/daily/Robin_24G_Car_maint_269a.bin` | 六轴校准维护 | 17716 | `F8E59BD29D35C2D8138F9CE60D5202C32907DFB50C7B469EFF60DF123B5C5C38` | 0x4000 |

## 当前浮点诊断

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `firmware_delivery/diagnostics/Robin_24G_Car_float_probe_acceptance.bin` | FloatProbe 无桨验收 | 30356 | `C8DD8F34A28F6042985817870C95F8DEE2C7282763EE8E6AAA055EC29E9E4395` |

## 历史镜像恢复

清理前提交：

```text
5634942b366e1da32463a170254177044ca95875
5634942 补充FloatProbe板端固定向量与RAM计时
```

恢复命令模板：

```powershell
cmd /c "git show 5634942:firmware_delivery/<旧路径> > firmware_delivery/archive/<文件名>"
Get-FileHash firmware_delivery\archive\<文件名> -Algorithm SHA256
```

| 历史文件 | 原路径 | 字节 | SHA256 | 用途 |
|---|---|---:|---|---|
| `Robin_24G_Car_flight_control_imu_split_candidate.bin` | `candidates/...` | 24628 | `2ED56FC5A0FD258F3028FF881D96890B7DA4AC73569D7D2CC0F864B67714D847` | 已验收 IMU 拆分候选 |
| `Robin_24G_Car_flight_control_attitude_split_candidate.bin` | `candidates/...` | 24644 | `658680321C9573710167E24D4EB08C6B7F41187353BFD590004D2DBDD2FBEA6A` | 姿态估计拆分候选 |
| `Robin_24G_Car_flight_control_alignfix.bin` | `candidates/...` | 24900 | `008FB301A43782E1F74046C755FC8D942229C6468D68F18057C5E73AF8449087` | 旧飞行回退候选 |
| `Robin_24G_Car_flight_arm_debug_alignfix.bin` | `candidates/...` | 30452 | `1FA9323EF35333E201C87A32E4AE6B00F87508C0CC725FFE93BDA10817A1E189` | 解锁诊断 |
| `Robin_24G_Car_ground_baro_bdt.bin` | `candidates/...` | 26804 | `6BF6D562B93E8EFBB40C141BBE633C153CD78AF2C9180D0DD592CCF8BF600929` | 气压基础诊断 |
| `Robin_24G_Car_ground_baro_drift_bdt.bin` | `candidates/...` | 26804 | `1A470B06E3A6A46A6D4CE651F9716ED548F83B408DDF8AE815E01ACEFD8ED898` | 气压漂移诊断 |
| `Robin_24G_Car_ground_baro_temp_bdt.bin` | `candidates/...` | 27172 | `D7F430B27BFF7470B5AB670A23F4A8A8151559F90A6E95E7E666B1C8D72DDDE8` | 气压温度诊断 |
| `Robin_24G_Car_ground_uart_diag.bin` | `candidates/...` | 26164 | `4A8B851CF902EFDBEEDA12EEF46BE3494B2D6BF0200BA4EBF773CD2F6192C3D2` | 地面 UART 对照 |
| `Robin_24G_Car_ground_uart_yaw_sym.bin` | `candidates/...` | 26292 | `A8C7D563416D8EE45288C79442780A1F83180A6F817D27F5D669BE9B128C776F` | 偏航对称对照 |
| `Robin_24G_Car_flight_control.bin` | `daily/...` | 28500 | `AA3D53590D2C366EE203B9840207ABCA4E434E5281C77A72FB9F4C59AFEEAB60` | 旧 200 Hz 飞行 |
| `Robin_24G_Car_flight_arm_debug.bin` | `arm_debug/...` | 33876 | `DFDBE4E4C6888388EAC037DF88333A55E796A7C054A80C2C045A2705458A3955` | 旧解锁诊断 |
| `Robin_24G_Car_timing_before_a76d5b6.bin` | `diagnostics/...` | 24660 | `8863645DCC86ACB3B8CEE8AC06426215C8D95ED348E5AC02B0DB78C948F3EE1E` | 拆分前计时 |
| `Robin_24G_Car_timing_after_e6905f0.bin` | `diagnostics/...` | 24804 | `A124973E3C89CF6153818D88E5D3F8AF9E4A94DC0908E20BEAB85E8D8945274B` | 拆分后计时 |
| `Robin_24G_Car_float_probe_softfloat3.bin` | `diagnostics/...` | 29668 | `B9614B760C9878D2818D155056D244F9250AF6F505CDE2CB935CB59D43BA124F` | 旧 FloatProbe |

恢复前请保留现有文件；历史镜像只用于对照，不参与日常校验。

## 原始出厂镜像

仍保留在：

```text
firmware_baseline/Robin_24G_Car_Flash/Robin_24G_Car_Flash.bin
firmware_baseline/Robin_24G_Bootloader_Flash/Robin_24G_Bootloader_Flash.bin
firmware_baseline/Robin_24G_Remote_Flash/Robin_24G_Remote_Flash.bin
```

## 校验

日常只校验唯一飞行镜像、辅助固件、当前诊断和原始基线：

```powershell
python firmware_delivery\verify_hashes.py
```

历史恢复文件的哈希必须单独核对；不要放入 `candidates` 作为日常飞行镜像。

## IMU float 对照

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `firmware_delivery/diagnostics/Robin_24G_Car_imu_float_control.bin` | 关闭每拍探针对照 | 29972 | `D7636CFDCF1580D58434ECDD3C9EE0708C583EA1BFD2AB93997A73B992476848` |
| `firmware_delivery/diagnostics/Robin_24G_Car_imu_float_bypass.bin` | 每拍 IMU float 旁路 | 30628 | `3FD91E7EF026365EA1B8D7D44038B748C169D4AE546E9D9A70BA57CD4870CA78` |
## IMU 浮点替换

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `firmware_delivery/diagnostics/Robin_24G_Car_imu_float_replace.bin` | IMU 浮点预处理替换诊断 | 31748 | `9724C4AE1E486375E08F7E266757877B16418EB0C80EE6F3AD80FAEC809F0DE5` |
## 全浮点飞控原型

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `firmware_delivery/diagnostics/Robin_24G_Car_full_float_proto.bin` | 全浮点控制拍诊断 | 30212 | `C4638DAABD777D06A83958D2305FC0F0708E62D43DE1704AA0F10884DC591DF3` |