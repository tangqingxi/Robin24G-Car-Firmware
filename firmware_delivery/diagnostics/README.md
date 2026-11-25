# 诊断镜像说明

本目录仅保留当前 FloatProbe 诊断；计时镜像和历史诊断已移到 Git 历史，按 `firmware_delivery/INVENTORY.md` 恢复。

## FloatProbe 验收

```text
Robin_24G_Car_float_probe_acceptance.bin
30164 字节
SHA256 53A3D744DA3CAD9AF2453BA2FB16FBEB6F49F30A02CFD42007986B4AAF2028F2
```

详细构建、RAM 字段和 BDT 读取见：

```text
tools\float_probe\README.md
```

## 恢复旧诊断

```powershell
cmd /c "git show 5634942:firmware_delivery/diagnostics/Robin_24G_Car_timing_before_a76d5b6.bin > firmware_delivery\archive\Robin_24G_Car_timing_before_a76d5b6.bin"
Get-FileHash firmware_delivery\archive\Robin_24G_Car_timing_before_a76d5b6.bin -Algorithm SHA256
```

旧文件列表和哈希见 `firmware_delivery/INVENTORY.md`。
