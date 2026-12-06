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

## 当前纯气压高度/垂速验证版

```text
firmware_delivery\diagnostics\Robin_24G_Car_baro64_est_diag.bin
33188 字节
SHA256 A78F3ABFBB4C4FE55D376B98BE1C7DE5E35B3473BAE17E3C4129500FB2958022
烧录地址 0x4000
```

说明见 `diagnostics/BARO64_EST_DIAG.md`。旧的 VF/AZHB、α–β 台架、
MotorDiag、AZ 来源、Z 轴和 4/8/16/32/64 Hz 纯测速镜像及配套 ELF/map
已移到 `archive/height_diag_20261205/`，清单和哈希见该目录
`ARCHIVE_MANIFEST.txt`。
## 油门映射说明

日常交付只引用 `Robin_24G_Car_flight_control_baseline.bin`。历史油门映射候选只保留在 Git 记录中，不作为日常推荐镜像。

后续标定要求见 [tools/regression/THROTTLE_CALIBRATION.md](../tools/regression/THROTTLE_CALIBRATION.md)。当前固件仍使用 `29215e9` 原映射。
