# 当前固件交付

## 日常唯一飞行镜像

| 文件 | 用途 | 烧录地址 |
|---|---|---|
| [Robin_24G_Car_flight_control_baseline.bin](Robin_24G_Car_flight_control_baseline.bin) | **唯一现行飞行基线** | `0x4000` |

```text
源码基准：29215e9
构建开关：-DC_FLIGHT_CONTROL_EN=1
气压：C_FLIGHT_BARO_EN=0
字节数：24516
SHA256：C4DE867D9C8C0B0937382EABF50DAFD307FD43BDA2994A98DE43473FEAAB07F2
烧录地址：0x4000
```

## 辅助固件

| 文件 | 用途 | 烧录地址 |
|---|---|---|
| [Robin_24G_Bootloader_no_ota.bin](candidates/Robin_24G_Bootloader_no_ota.bin) | 无 OTA bootloader | `0x0` |
| [Robin_24G_Remote_logkey.bin](candidates/Robin_24G_Remote_logkey.bin) | 遥控器恢复 | `0x0` |
| [Robin_24G_Car_maint_269a.bin](daily/Robin_24G_Car_maint_269a.bin) | 六轴校准维护 | `0x4000` |

## FloatProbe 诊断

仅用于无桨验收，不作为飞行镜像：

```text
firmware_delivery\diagnostics\Robin_24G_Car_float_probe_acceptance.bin
30356 字节
SHA256 C8DD8F34A28F6042985817870C95F8DEE2C7282763EE8E6AAA055EC29E9E4395
```

构建和读数说明：

```text
tools\float_probe\README.md
```

## 目录约定

唯一 Telink 工程：

```text
telink_b85m_platform_src1015\project\tlsr_tc32\tc122x
```

该目录保留：

```text
.project
.cproject
boot.link
link/
机载、Bootloader、遥控器构建配置
```

日常不再使用的 `BaroFixedFinal`、`BaroOffTask`、`BaroOnTask`、`OffVerify2/3`、`OnVerify2/3`、`FloatProbe` 构建目录已移除。

历史候选、计时镜像、旧出厂镜像和旧诊断镜像恢复步骤见：

```text
firmware_delivery\INVENTORY.md
```

## 校验

```powershell
python firmware_delivery\verify_hashes.py
```

日常校验只检查唯一飞行镜像、辅助固件、当前 FloatProbe 和原始基线；历史镜像按 INVENTORY 的单文件命令恢复并核对。

## 说明

- 飞控算法和参数未改；
- 1 Hz 气压代码仍保留，默认关闭；
- 本轮未烧录、未操作实机。

## IMU float 无桨对照

| 模式 | 镜像 | 字节 | SHA256 |
|---|---|---:|---|
| 关闭每拍探针 | `diagnostics/Robin_24G_Car_imu_float_control.bin` | 29972 | `D7636CFDCF1580D58434ECDD3C9EE0708C583EA1BFD2AB93997A73B992476848` |
| 每拍旁路 float | `diagnostics/Robin_24G_Car_imu_float_bypass.bin` | 30628 | `3FD91E7EF026365EA1B8D7D44038B748C169D4AE546E9D9A70BA57CD4870CA78` |

BDT 地址和字段见 `diagnostics/IMU_FLOAT_COMPARE.md`。
## IMU 浮点替换

```text
firmware_delivery\diagnostics\Robin_24G_Car_imu_float_replace.bin
31748 字节
SHA256 9724C4AE1E486375E08F7E266757877B16418EB0C80EE6F3AD80FAEC809F0DE5
```

BDT：

```text
mem 0x841938 0x1D8
```

说明见 `diagnostics/IMU_FLOAT_REPLACE.md`。
## 全浮点飞控原型

```text
firmware_delivery\diagnostics\Robin_24G_Car_full_float_proto.bin
30388 字节
SHA256 7B8150319721BE51ED041E856508405C45F2534C78B9F076C168FF8142DFC6FF
```

BDT：

```text
mem 0x841968 0x214
```

说明见 `diagnostics/FULL_FLOAT_PROTO.md`。