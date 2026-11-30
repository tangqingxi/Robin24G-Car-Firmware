# 当前固件交付

## 唯一日常飞行镜像

| 文件 | 用途 | 烧录地址 |
|---|---|---|
| [Robin_24G_Car_flight_control_baseline.bin](Robin_24G_Car_flight_control_baseline.bin) | 唯一现行飞行基线 | `0x4000` |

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

## 校验

```powershell
python firmware_delivery\verify_hashes.py
```

日常只检查唯一飞行镜像、辅助固件和原始基线。历史镜像按 `INVENTORY.md` 的 Git 命令恢复并单独核对。

## 浮点试验历史

浮点试验镜像已移出当前交付目录，源码和镜像通过 Git 查看：

```text
历史提交：a5a86ad
全浮点无桨诊断：整拍最大 18.520 ms，累计新增漏拍 4221，最小余量 0
结论：整拍未达到 5 ms，当前 TC122x 全浮点迁移路线停止
```

## 说明

- 本轮恢复定点主链；
- 1 Hz 气压测量和定点温补保留，默认关闭；
- 唯一 Telink 工程仍为 `telink_b85m_platform_src1015\project\tlsr_tc32\tc122x`；
- 本轮未烧录、未操作实机。

## az / hb 诊断

```text
firmware_delivery\diagnostics\Robin_24G_Car_azhb_diag.bin
30628 字节
SHA256 97A727E8301F1B28B2A9D3C4517B3294CD55A309DAFF55953AB1DCD79B01E76F
```

BDT：

```text
mem 0x841BD4 0x8C
```

说明见 `diagnostics/AZ_HB_DIAG.md`。
## VerticalFilter 固定向量诊断

```text
firmware_delivery\diagnostics\Robin_24G_Car_vf_diag.bin
33668 字节
SHA256 0CEEFDDA8516FF8E3B1F4A125DA5C68BFCE2B13283C8931605D352982A8F5806
0x4000
mem 0x841B1C 0x9C
```
## 油门映射说明

日常交付只引用 `Robin_24G_Car_flight_control_baseline.bin`。历史油门映射候选只保留在 Git 记录中，不作为日常推荐镜像。

后续标定要求见 [tools/regression/THROTTLE_CALIBRATION.md](../tools/regression/THROTTLE_CALIBRATION.md)。当前固件仍使用 `29215e9` 原映射。
## 当前定高候选

| 文件 | 用途 | 烧录地址 |
|---|---|---|
| [Robin_24G_Car_alt_hold_current.bin](candidates/Robin_24G_Car_alt_hold_current.bin) | 当前待测 K3 定高候选 | `0x4000` |

对应构建文件：

```text
firmware_delivery/candidates/Robin_24G_Car_alt_hold_current.elf
firmware_delivery/candidates/Robin_24G_Car_alt_hold_current.map
```

BIN：

```text
35540 字节
SHA256 31A0E21692A55563E3A1FF65B08ABD24491A62F891D743AE47994C0DA5F81494
```