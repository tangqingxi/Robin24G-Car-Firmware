# 历史索引

本目录保存已退出日常交付、但仍可作为对照或回退参考的镜像和说明。
更早的 `archive/` 镜像见 `../INVENTORY.md` 的历史部分。

## 旧 K3 纯 P 候选

```text
history/k3_pure_p/Robin_24G_Car_baro64_k3_cand.bin
history/k3_pure_p/Robin_24G_Car_baro64_k3_cand.elf
history/k3_pure_p/Robin_24G_Car_baro64_k3_cand.map
history/k3_pure_p/BARO64_K3_CAND.md
```

- 用途：限幅高度 P 的 3 秒低通 K3 候选，供对照。
- BIN：32116 字节，SHA256
  `601C78236174BB1D4541C1F58A6DCC7C1389F35F41B176CBAA1449B6BA589862`。
- 源码：本轮本地源码提交（见 `../manifest.json` 的 history 条目）。
  该 BIN 在本轮整理前是未跟踪文件，Git 历史中没有原始镜像；以本目录
  现存文件为准。

## 旧 AutoAlt 姿态定高

```text
history/alt_hold_auto/Robin_24G_Car_alt_hold_auto_c3a6001.bin
```

- 用途：AutoAlt 姿态定高历史候选，已退出当前交付。
- BIN：SHA256
  `62002E3573D71AD6125CB3D42845F6758DE21B1CB6EE8C261C75F7A4C5673B5B`。
- 恢复：`git show faebca0:firmware_delivery/diagnostics/Robin_24G_Car_alt_hold_auto_c3a6001.bin`
  （更早的 `0fe2224` 从 `Robin_24G_Car_vf_diag.bin` 改名而来）。

## 退役气压原始串口诊断

```text
history/baro_raw_uart/BARO_RAW_UART.md
history/baro_raw_uart/Robin_24G_Car_baro_raw_uart_4hz_osr8.bin
```

- 用途：4 Hz/OSR8 原始气压 UART 诊断，已被 64 Hz 纯气压诊断取代。
- BIN：SHA256
  `C95498D3E4BE229588B66D13FD3D57D7CB1F92310170F483EEA1D688F20E178A`。
- 恢复：`git show faebca0:firmware_delivery/diagnostics/Robin_24G_Car_baro_raw_uart_4hz_osr8.bin`
  和 `git show faebca0:firmware_delivery/diagnostics/BARO_RAW_UART.md`。

## 历史详细说明

```text
history/README_DETAIL.md
```

- 用途：早期交付目录的详细构建/核对说明，保留作历史参考。
- 文件中的目录路径是整理前的旧路径，当前入口以 `../README.md`、
  `../INVENTORY.md` 和 `../manifest.json` 为准。
- 恢复：`git show faebca0:firmware_delivery/README_DETAIL.md`。

## 旧 archive 镜像

`archive/` 下的历史飞行、400 Hz、姿态、气压地面诊断和
`archive/height_diag_20261205/` 仍按原路径保留；各件的字节数和
SHA256 见 `../INVENTORY.md` 的“历史镜像恢复”表。
